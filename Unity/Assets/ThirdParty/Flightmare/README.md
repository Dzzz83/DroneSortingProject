# Flightmare calculation adaptation

`Scripts/Flight/FlightMath.cs` and the motor allocation/rate path in
`PhysicsFlightController.cs` adapt the public MIT Flightmare calculations at
https://github.com/uzh-rpg/flightmare/tree/d4218aedac18cbe9364a0a0df10ab992c4b65e4f:

- `flightlib/src/objects/quadrotor.cpp`: `runMotors`, `runFlightCtl`.
- `flightlib/src/dynamics/quadrotor_dynamics.cpp`: quadratic thrust conversion,
  clamping and allocation; body-rate gyroscopic compensation.

The preserved notice is in LICENSE.txt. This is a C# adaptation using Unity's
body/contact integrator, not the Flightmare simulator. Reference coefficients
are project assumptions: quadratic thrust with b=c=0, four saved-model mounts,
+Y thrust, reaction signs +,-,+,-. Allocation uses actual cross products instead
of assuming upstream's rotor order/basis. The position, attitude, heading,
contact observation, drag and transport code are project additions.

`PhysicsFlightVerification` checks independent reference vectors, including
unequal thrust, saturation, exponential RPM transients and off-axis body rates.
See docs/physics-flight.md for parameter provenance and measured acceptance.
