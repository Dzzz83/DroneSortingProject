# Reusing drone physics for warehouse sensing experiments

## Answer and scope

Reusable implementations exist. **Shortlist Flightmare's public dynamics core
for an initial licensed evaluation, and McGill Robotics' Unity/PX4 simulator as
the closest technical match if its reuse terms can be clarified.** Neither is a
drop-in replacement for this project's motion executor. KestrelFPV is a smaller
Unity-native reference, but its age and controller assumptions make it a less
attractive foundation. PX4 with current Gazebo is the stronger alternative when
changing simulator platforms is acceptable.

This recommendation is an engineering assessment from documentation and source
inspection, not a completed integration or physics validation. Research did not
install dependencies, import Unity projects, run upstream tests or fly a simulated
mission.

The target is the existing Unity **6000.6.0f1**, HDRP warehouse and ROS 1 Noetic
project on `experiment/front-side-sensors`, with static obstacle avoidance first
and future dynamic-obstacle work. Preserve the scene, physically mounted sensors,
package mechanics and ROS ownership of navigation. Local configuration is in
[ProjectVersion.txt](../../Unity/ProjectSettings/ProjectVersion.txt),
[manifest.json](../../Unity/Packages/manifest.json) and
[package.xml](../../ROS1/package/package.xml).

The current drone is explicitly kinematic with gravity disabled, and movement
changes its transform. Attached packages are also kinematic and parented to their
mount. Thus a new flight model must replace execution and account for payload
properties, rather than merely enabling a Rigidbody. See
[WarehouseSetup.cs](../../Unity/Assets/Scripts/Warehouse/WarehouseSetup.cs),
[DroneCommandSubscriber.cs](../../Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs)
and [DeliveryPackage.cs](../../Unity/Assets/Scripts/Packages/DeliveryPackage.cs).

## Candidate comparison

| Candidate | Implemented approach | Fit for this project | Main limitation |
| --- | --- | --- | --- |
| [Flightmare](https://github.com/uzh-rpg/flightmare) | Separate C++ rigid-body dynamics, motor response and low-level control; Unity rendering | Public MIT-licensed dynamics can be evaluated without replacing the warehouse | Custom integration; older build instructions and inaccessible documented Unity source |
| [McGill drone-SW-Unity-Sim](https://github.com/mcgill-robotics/drone-SW-Unity-Sim) | Unity Rigidbody with rotor forces/torques, motor lag, drag and PX4 SITL | Same Unity version; closest complete Unity physics/autopilot architecture found | No explicit license identified; Linux untested by authors; ROS 2 examples |
| [KestrelFPV](https://github.com/eleurent/KestrelFPV) | Unity force/torque model, motor mixing and attitude/vertical controllers | Small MIT-licensed C# reference for extracting selected components | Unity 5.1.2, manual/racing workflow and hard-coded vehicle assumptions |
| [PX4-Autopilot + Gazebo](https://github.com/PX4/PX4-Autopilot) | Flight-controller SITL coupled to an established simulator | Alternative baseline for flight-control and later hardware-oriented work | Does not insert physics into our Unity scene; environment and bridge migration |
| [Project AirSim](https://github.com/iamaisim/ProjectAirSim) | C++ Fast Physics with controllers and multiple hosts | Relevant reusable architecture and physics reference | Its Unity host is explicitly unmaintained and unsupported |

The sections below provide the evidence and qualifications behind this table.

## Flightmare: preferred public dynamics candidate

Flightmare separates physics from Unity rendering. Its inspected C++ code
integrates position, velocity, quaternion attitude and angular velocity, computes
acceleration from rotated motor thrust and gravity, and applies rigid-body torque
dynamics. It includes motor saturation, a first-order motor response and an RK4
integrator with a maximum internal step of 2.5 ms. Inputs can be individual rotor
thrusts or collective thrust plus body-rate commands. These are implemented
behaviors, rather than conclusions based only on the README.
[Dynamics source](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/flightlib/src/dynamics/quadrotor_dynamics.cpp),
[vehicle, motor and integration source](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/flightlib/src/objects/quadrotor.cpp).

It also provides source tests for hover, free fall, thrust and body-rate execution;
these were inspected, not run. The actual license file is MIT, even though GitHub's
metadata did not identify a standard SPDX license.
[Tests](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/flightlib/tests/objects/quadrotor.cpp),
[license](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/LICENSE).

There are substantial integration qualifications:

- The core command interface is below our mission's position/velocity level; an
  outer controller is still required. The documented ROS example instead combines
  RotorS dynamics, RPG Quadrotor Control and Flightmare rendering. That example is
  a different dynamics path from Flightmare's own core.
  [Official ROS example](https://github.com/uzh-rpg/flightmare/wiki/Basic-Usage-with-ROS),
  [RPG Quadrotor Control](https://github.com/uzh-rpg/rpg_quadrotor_control).
- Its Unity instructions target 2020.1.10 and direct users to
  `uzh-rpg/rpg_flightmare_unity`. That repository URL returned 404 through the
  GitHub API during this research. An open user report describes the same source
  access problem; the report is corroboration of an access issue, not proof that
  every installation fails.
  [Unity build instructions](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/docs/source/building_flightmare_binary/standalone.rst),
  [source access issue #226](https://github.com/uzh-rpg/flightmare/issues/226).
- The normal installation instructions include Python 3.6 and older ROS/Gazebo
  dependencies. They should be treated as historical instructions, not copied into
  our host or Noetic environment without evaluation.
  [Quick start](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/docs/source/getting_started/quick_start.rst).
- The inspected core does not implement our warehouse gripper or an offset
  carried-package model. Its inertia is derived from mass and arm length; adding
  package mass alone would not capture the offset load's inertia/centre of mass.
  Collision reporting is also not a replacement for our physical geometry checks.
  [Dynamics and inertia](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/flightlib/src/dynamics/quadrotor_dynamics.cpp),
  [vehicle implementation](https://github.com/uzh-rpg/flightmare/blob/d4218aedac18cbe9364a0a0df10ab992c4b65e4f/flightlib/src/objects/quadrotor.cpp).

**Assessment:** evaluate the public dynamics library independently and connect
its computed state to our own Unity scene if it passes a small bench trial.
Do not make adopting the old Flightmare renderer a prerequisite.

## McGill: closest Unity/PX4 implementation, conditional on reuse terms

The project requires exactly **Unity 6000.6.0f1** and **PX4 v1.17.0 SITL**. Unity
owns physics and sensors; PX4 receives simulated sensor data and returns actuator
commands through MAVLink. ROS 2 integration is optional. Its documentation reports
execution on macOS Apple silicon only; Ubuntu support for the complete project
has not been demonstrated there.
[README](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/blob/c3e42ad681e7617d79e88b738d9fd315e1be49de/README.md),
[setup and tested-platform scope](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/blob/c3e42ad681e7617d79e88b738d9fd315e1be49de/docs/Setup.md).

The inspected rotor code uses `AddForceAtPosition` and `AddTorque`, first-order
spin-up/down response, optional command latency, thrust tables and rotor drag.
Vehicle configuration supplies mass, centre of gravity, inertia and actuator/sensor
mounts. Source tests cover lag, latency and reset behavior; no claim is made that
those tests passed locally.
[Rotor source](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/blob/c3e42ad681e7617d79e88b738d9fd315e1be49de/Assets/_Project/Scripts/Vehicle/Rotor.cs),
[architecture](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/blob/c3e42ad681e7617d79e88b738d9fd315e1be49de/docs/Architecture.md),
[rotor tests](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/blob/c3e42ad681e7617d79e88b738d9fd315e1be49de/Assets/Tests/EditMode/RotorDynamicsTests.cs).

No explicit reuse license was identified in the inspected tree or GitHub license
metadata. Clarify permission before copying source. The release API also returned
an empty list despite setup text describing downloadable release builds; packaged
availability should not be assumed.
[Inspected tree](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/tree/c3e42ad681e7617d79e88b738d9fd315e1be49de),
[repository metadata](https://api.github.com/repos/mcgill-robotics/drone-SW-Unity-Sim),
[releases](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/releases).

**Assessment:** technically promising, with more direct Unity reuse than
Flightmare, but not presently a license-cleared recommendation. Its geographic
NED/ENU/FRD/FLU conversions and simulation lockstep also differ from our warehouse
coordinate and wall-clock expiry contracts. Those adapters require explicit
design; matching Unity versions does not establish compatibility.
[Coordinate and timing contracts](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/blob/c3e42ad681e7617d79e88b738d9fd315e1be49de/docs/Architecture.md),
[our contracts](../architecture.md).

## Smaller Unity projects: useful references with important limits

**KestrelFPV** has MIT-licensed C# propeller thrust/torque calculations, motor
mixing and Rigidbody force application. Its controller supports stabilized angles,
body rates and vertical-speed control. However, the project records Unity
**5.1.2f1**, includes a Photon ownership dependency in its controller and hard-codes
small-drone geometry/control assumptions. Extracting selected code would require
porting, an autonomous command adapter and retuning for our much larger geometry
and payload. It is a reference or fallback candidate, not a ready warehouse drone.
[Propeller model](https://github.com/eleurent/KestrelFPV/blob/2be8a5383fcc5e8c067e57fae7b80db548ad967a/Assets/Scripts/PropellersController.cs),
[controller](https://github.com/eleurent/KestrelFPV/blob/2be8a5383fcc5e8c067e57fae7b80db548ad967a/Assets/Scripts/ControllerManager.cs),
[Unity version](https://github.com/eleurent/KestrelFPV/blob/2be8a5383fcc5e8c067e57fae7b80db548ad967a/ProjectSettings/ProjectVersion.txt),
[MIT license](https://github.com/eleurent/KestrelFPV/blob/2be8a5383fcc5e8c067e57fae7b80db548ad967a/LICENSE).

**UAVNeo-Simulator** is a recent Unity 6 educational alternative, but its source
contains behavior chosen for responsiveness: altered yaw coefficients, strong
input-dependent braking, near-zero velocity snapping and explicit redirection of
horizontal velocity during yaw. Those choices would confound measurements of
physical stopping and turning unless removed and replaced with justified models.
Its documented Unity version is 6000.4.5f1, and its repository license is GPLv3.
Its educational API uses UDP rather than our ROS graph.
[Flight source](https://github.com/MITUavNeo/UAVNeo-Simulator/blob/2f994eec20e053c4a9192c88be321b77a34723d4/UAVSim/Assets/Scripts/Drone/Flight.cs),
[README](https://github.com/MITUavNeo/UAVNeo-Simulator/blob/2f994eec20e053c4a9192c88be321b77a34723d4/README.md),
[license](https://github.com/MITUavNeo/UAVNeo-Simulator/blob/2f994eec20e053c4a9192c88be321b77a34723d4/LICENSE).

**Eliagiac/fpv-drone-simulator** applies a thrust force but changes attitude using
`MoveRotation`; the inspected controller is not a rotor-torque/attitude-dynamics
implementation. Its name and physics-engine usage alone do not establish the
flight behavior we need.
[Controller source](https://github.com/Eliagiac/fpv-drone-simulator/blob/main/FPV%20Drone%20Simulator/Assets/Scripts/DroneController.cs).

The small course-lab project
[aumuty/unity-quadcopter-real-time-simulator](https://github.com/aumuty/unity-quadcopter-real-time-simulator)
documents Euler/RK4 integration and altitude stabilization, but no license file
was identified in its tree or metadata. It was not selected for deeper evaluation.

## Larger simulator alternatives

**PX4 + current Gazebo:** PX4 is the flight controller, while Gazebo provides the
simulation. Official examples include an X500 with a front depth camera. Current
documentation targets newer Ubuntu versions: Harmonic on Ubuntu 22.04, with
additional supported Gazebo versions on 24.04. This is not an in-place addition to
our Ubuntu 20.04/Noetic environment or Unity warehouse. It is worth choosing if
the project prioritizes a supported flight-control simulation stack over keeping
the current engine. PX4's code license is BSD-3-Clause; simulator and dependency
licenses remain separate.
[PX4 repository and license](https://github.com/PX4/PX4-Autopilot),
[official Gazebo setup/models](https://docs.px4.io/main/en/sim_gazebo_gz/).

**RotorS:** an established ROS/Gazebo multirotor implementation with example
controllers and motor/aerodynamic source. The inspected motor plugin is
Apache-2.0 licensed. Its main instructions target Kinetic/Indigo and Gazebo
Classic, which reached end of life in January 2025. It is useful historical
reference code, but a poor default for a new simulator dependency.
[RotorS README](https://github.com/ethz-asl/rotors_simulator),
[motor source and license header](https://github.com/ethz-asl/rotors_simulator/blob/cd813b7a8c375d677352aa20ad20047feb661126/rotors_gazebo_plugins/src/gazebo_motor_model.cpp),
[Gazebo Classic status](https://classic.gazebosim.org/).

**Project AirSim:** MIT-licensed Fast Physics models a rigid drone body, rotor
mass and aerodynamic drag. Its current maintained workflows include Unreal and
a lightweight runtime. However, the Unity host is explicitly unmaintained,
unsupported and based on Unity 2020.3.36f1. The lightweight runtime does not supply
the warehouse meshes, rendered cameras/LiDAR or general mesh collision support.
Neither route directly replaces our Unity flight executor.
[Fast Physics](https://github.com/iamaisim/ProjectAirSim/blob/aa22f41c2ee11e9d26d951ecb4119150aafaa076/docs/physics/fast-physics.md),
[Unity status](https://github.com/iamaisim/ProjectAirSim/blob/aa22f41c2ee11e9d26d951ecb4119150aafaa076/unity/README.md),
[runtime scope](https://github.com/iamaisim/ProjectAirSim/blob/aa22f41c2ee11e9d26d951ecb4119150aafaa076/README.md).
Cosys-AirSim also explicitly dropped Unity environments, so it is primarily an
Unreal migration option here.
[Cosys-AirSim README](https://github.com/Cosys-Lab/Cosys-AirSim).

## Maintenance evidence

The following are observed **default-branch head commit dates**, not guarantees
of support or dates of the last physics change. Repository-wide push timestamps
can differ. None of these seven repositories was marked archived in the inspected
API metadata. Selection was based on fit and source behavior, not star counts.

| Repository | Default-branch head checked | Head commit date |
| --- | --- | --- |
| Flightmare | [d4218ae](https://github.com/uzh-rpg/flightmare/commit/d4218aedac18cbe9364a0a0df10ab992c4b65e4f) | 2023-05-15 |
| McGill Unity/PX4 | [c3e42ad](https://github.com/mcgill-robotics/drone-SW-Unity-Sim/commit/c3e42ad681e7617d79e88b738d9fd315e1be49de) | 2026-11-25 |
| KestrelFPV | [2be8a53](https://github.com/eleurent/KestrelFPV/commit/2be8a5383fcc5e8c067e57fae7b80db548ad967a) | 2024-04-05 |
| UAVNeo | [2f994ee](https://github.com/MITUavNeo/UAVNeo-Simulator/commit/2f994eec20e053c4a9192c88be321b77a34723d4) | 2026-12-05 |
| Project AirSim | [aa22f41](https://github.com/iamaisim/ProjectAirSim/commit/aa22f41c2ee11e9d26d951ecb4119150aafaa076) | 2026-12-03 |
| RotorS | [cd813b7](https://github.com/ethz-asl/rotors_simulator/commit/cd813b7a8c375d677352aa20ad20047feb661126) | 2021-07-06 |
| PX4 | [52a461d](https://github.com/PX4/PX4-Autopilot/commit/52a461d0c0a28525e5fa6d5f16b4ec0c3a6796ec) | 2026-12-09 |

Flightmare's latest release API returned tag `0.0.5`, published 2020-12-01.
KestrelFPV's 2024 head updates binary URLs; it does not establish a recent physics
modernization.
[Flightmare release](https://github.com/uzh-rpg/flightmare/releases/tag/0.0.5),
[KestrelFPV head change](https://github.com/eleurent/KestrelFPV/commit/2be8a5383fcc5e8c067e57fae7b80db548ad967a).

## Recommended evaluation and remaining work

The next action would be a small, isolated physics evaluation before changing
production mission contracts. This research does not authorize that implementation.

1. Evaluate Flightmare's public dynamics core without its renderer. Also resolve
   McGill's reuse terms as an alternative; if suitable, its Unity-native
   physics with PX4 may avoid more integration work. No author was contacted.
2. Require stable hover, forward acceleration, braking and a stopped yaw maneuver.
   Measure response and stopping distance at more than one speed and simulation
   step size. Repeat with a rigid offset payload and justified mass/inertia.
3. Verify that attitude changes actually move the body-mounted sensors, and that
   collision evaluation covers rotors, body, gripper and package throughout motion.
4. Connect one authoritative dynamics executor to the existing ROS guidance.
   The planner supplies movement intentions; the flight controller tracks them;
   sensors and collision observation use the resulting physical state. If dynamics
   runs externally, Unity may display that integrated pose, but must not also run
   a competing independent body simulation.
5. Redesign STOP/expiry and clearance approval together: a dynamics-based drone
   cannot physically freeze when a segment expires. Braking, latency, tracking
   error, rotation, load changes, resets and sensor loss need explicit contracts.
   Then repeat the controlled sensor-placement comparisons with the same model.

These are proposed checks, not results. No inspected candidate was shown in this
research to handle our gripper, payload geometry, warehouse sensors, freshness
protocol and Linux/Unity/Noetic environment together. No independent calibration
against a matching physical delivery drone was established by this investigation.

## Research metadata

Initially researched: **2026-12-09**.

Sources were official repository files, GitHub metadata/release/issue endpoints
and simulator documentation. Critical source links are pinned to the inspected
default-branch heads where practical. Issue reports were used as reported
integration problems, not as measured failure rates. This was a focused survey
of Unity-compatible reuse and established flight-simulation alternatives, not an
exhaustive catalog or a runtime benchmark. Final documentation review checked
claim qualifications, source links, local references and the task diff.
