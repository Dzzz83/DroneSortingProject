using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using DroneDelivery;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Deterministic custom Editor checks using the actual saved vehicle; no navigation truth.</summary>
public static class PhysicsFlightVerification
{
    const string SettingsPath = "Assets/Settings/Flight/Resources/ReferenceFlight.asset";
    static readonly List<string> checks = new List<string>();
    static readonly List<BrakeMeasurement> brakes = new List<BrakeMeasurement>();
    static readonly List<TrackingMeasurement> tracking = new List<TrackingMeasurement>();
    struct TrackingMeasurement { public bool loaded; public float dt, error; }
    [Serializable] class BrakeMeasurement
    {
        public bool loaded;
        public int repeat;
        public float dt, requested_speed, actual_speed, distance, seconds;
    }
    [Serializable] class Measurements { public List<BrakeMeasurement> braking; }
    static string Output => Environment.GetEnvironmentVariable("PHYSICS_OUTPUT") ?? "../ROS1/build/physics-verification/implementation";

    [MenuItem("Drone Delivery/Flight Profile/Warehouse HOLD (next Play)")]
    public static void SelectWarehouseHold()
    {
        SelectProfile(false, true);
    }

    static void SelectProfile(bool bench, bool hold)
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Stop Play before changing profile.");
        SessionState.SetBool("Drone.PhysicsBench", bench);
        SessionState.SetBool("Drone.WarehouseHold", hold);
    }

    [MenuItem("Drone Delivery/Flight Profile/Physics Bench (next Play)")]
    public static void SelectPhysics()
    {
        SelectProfile(true, false);
        Debug.Log("Selected physics_bench for next Play; clear area at Unity (-200,10,-200).");
    }
    [MenuItem("Drone Delivery/Flight Profile/Legacy (next Play)")]
    public static void SelectLegacy()
    {
        SelectProfile(false, false);
        Debug.Log("Selected legacy kinematic flight for next Play.");
    }

    public static FlightSettings LoadSettings()
    {
        var settings = AssetDatabase.LoadAssetAtPath<FlightSettings>(SettingsPath);
        if (settings == null)
        {
            settings = ScriptableObject.CreateInstance<FlightSettings>();
            AssetDatabase.CreateAsset(settings, SettingsPath);
            AssetDatabase.SaveAssets();
        }
        settings.Validate();
        return settings;
    }

    static void Require(bool condition, string description)
    {
        if (!condition) throw new InvalidOperationException(description);
        checks.Add(description);
    }
    static void Near(float actual, float expected, float tolerance, string description)
        => Require(Mathf.Abs(actual - expected) <= tolerance, $"{description}: {actual:G8} expected {expected:G8} tolerance {tolerance:G4}");

    [MenuItem("Drone Delivery/Verify Physics Flight")]
    public static void Run()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Stop Play first.");
        if (!Application.isBatchMode && EditorSceneManager.GetActiveScene().isDirty)
            throw new InvalidOperationException("Save scene edits before verification.");
        Directory.CreateDirectory(Output);
        checks.Clear();
        brakes.Clear();
        tracking.Clear();
        var previousMode = Physics.simulationMode;
        float previousStep = Time.fixedDeltaTime;
        try
        {
            EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
            // OpenScene unloads assets held only in managed local variables.
            var settings = LoadSettings();
            ModelChecks(settings);
            Audit(settings);
            Physics.simulationMode = SimulationMode.Script;
            IntegratorChecks(settings);
            ProtocolChecks(settings);
            CollisionChecks(settings);
            foreach (float dt in new[] { .005f, .0025f })
            foreach (bool loaded in new[] { false, true })
                FlightChecks(settings, dt, loaded, 0, true);
            foreach (float dt in new[] { .005f, .0025f })
            foreach (bool loaded in new[] { false, true })
            for (int repeat = 0; repeat < 3; repeat++) FlightChecks(settings, dt, loaded, repeat);
            foreach (bool loaded in new[] { false, true })
            {
                float coarse = tracking.Where(t => t.loaded == loaded && t.dt == .005f).Average(t => t.error);
                float fine = tracking.Where(t => t.loaded == loaded && t.dt == .0025f).Average(t => t.error);
                Require(Mathf.Abs(coarse - fine) <= Mathf.Max(.01f, fine * .05f), $"Settled tracking convergence loaded={loaded} coarse={coarse} fine={fine}");
            }
            foreach (bool loaded in new[] { false, true })
            foreach (float speed in new[] { .5f, 1f, 2f })
            {
                float coarse = brakes.Where(b => b.loaded == loaded && b.requested_speed == speed && b.dt == .005f).Average(b => b.distance);
                float fine = brakes.Where(b => b.loaded == loaded && b.requested_speed == speed && b.dt == .0025f).Average(b => b.distance);
                Require(Mathf.Abs(coarse - fine) <= Mathf.Max(.01f, fine * .05f), $"Stopping convergence loaded={loaded} speed={speed} coarse={coarse} fine={fine}");
            }
            File.WriteAllText(Path.Combine(Output, "measurements.json"), JsonUtility.ToJson(new Measurements { braking = brakes }, true));
            File.WriteAllLines(Path.Combine(Output, "checks.txt"), checks);
            Debug.Log($"PHYSICS_FLIGHT_CHECKS_PASS {checks.Count} assertions; output={Output}");
        }
        catch (Exception error)
        {
            File.WriteAllLines(Path.Combine(Output, "checks.txt"), checks.Concat(new[] { "FAILED: " + error }));
            throw;
        }
        finally { Physics.simulationMode = previousMode; Time.fixedDeltaTime = previousStep; }
    }

    static void ModelChecks(FlightSettings settings)
    {
        foreach (var edit in new Action<FlightSettings>[] {
            value => value.mass = float.NaN,
            value => value.inertia = new Vector3(-1, 2, 3),
            value => value.packageMass = 100,
            value => value.rotorPositions = new Vector3[4],
            value => value.maximumMotorSpeed = float.MaxValue })
        {
            var invalid = UnityEngine.Object.Instantiate(settings);
            bool rejected = false;
            try { edit(invalid); invalid.Validate(); }
            catch (InvalidOperationException) { rejected = true; }
            finally { UnityEngine.Object.DestroyImmediate(invalid); }
            Require(rejected, "Invalid physical parameters block movement");
        }
        // Independent pinned-source vectors: reference k=.00003, tau=.05, mount arm=.91.
        Near(FlightMath.MotorStep(0, 7.5f, settings, .05f), 316.06028f, .0001f, "RPM first-order step");
        Near(FlightMath.MotorStep(0, 300, settings, .05f), 632.12056f, .0002f, "Thrust saturation before inverse map");
        Vector4 result = FlightMath.Allocation(settings) * new Vector4(1, 2, 3, 4);
        Near(result.x, 10, .00001f, "Unequal rotor collective");
        Near(result.y, 3.64f, .00001f, "Unequal rotor roll torque");
        Near(result.z, -.12f, .00001f, "Alternating rotor yaw torque");
        Near(result.w, 0, .00001f, "Unequal rotor pitch torque");
        Vector3 torque = FlightMath.RateTorque(new Vector3(.4f, -.2f, .3f), new Vector3(.1f, .2f, -.3f), new Vector3(1, 2, 3), 12);
        Require(Vector3.Distance(torque, new Vector3(3.54f, -9.54f, 21.62f)) < .00001f, "Nonzero body-rate gyroscopic reference");
        Require(DroneRosFrames.ToRosAngular(new Vector3(0, 1, 0)) == new Vector3(0, 0, -1), "Axial Y/Z reflection sign");
        Require(DroneRosFrames.ToRosWorld(Vector3.up) == Vector3.forward &&
            DroneRosFrames.ToRosWorld(Vector3.forward) == Vector3.up &&
            DroneRosFrames.ToRosWorld(Vector3.right) == Vector3.right, "World basis conversion");
        Require(DroneRosFrames.ToRosAngular(Vector3.right) == Vector3.left &&
            DroneRosFrames.ToRosAngular(Vector3.forward) == Vector3.down, "Axial basis signs");
        Quaternion body = DroneRosFrames.ToRosBodyRotation(Quaternion.identity);
        Require(Vector3.Distance(body * Vector3.right, Vector3.down) < .00001f &&
            Vector3.Distance(body * Vector3.up, Vector3.right) < .00001f &&
            Vector3.Distance(body * Vector3.forward, Vector3.forward) < .00001f, "Identity body FLU basis");
        Quaternion yawed = DroneRosFrames.ToRosBodyRotation(Quaternion.Euler(0, 90, 0));
        Require(Vector3.Distance(yawed * Vector3.right, Vector3.left) < .00001f &&
            Vector3.Distance(yawed * Vector3.up, Vector3.down) < .00001f, "Yawed body basis");
        Vector3 world = new Vector3(2, -3, 5);
        Require(DroneRosFrames.FromRos(DroneRosFrames.ToRosWorld(world)) == world, "World conversion round trip");
        Vector4 inverse = FlightMath.Allocation(settings).inverse * result;
        Require((inverse - new Vector4(1, 2, 3, 4)).magnitude < .0001f, "Full allocation inversion");
        Vector4 limited = FlightMath.Allocate(FlightMath.Allocation(settings).inverse, 40, Vector3.up * 30, settings.MaximumThrust, out float scale);
        Near(limited.x + limited.y + limited.z + limited.w, 40, .0001f, "Torque saturation preserves collective");
        Require(scale < 1 && limited.x >= 0 && limited.x <= settings.MaximumThrust && limited.y >= 0 && limited.y <= settings.MaximumThrust,
            "Torque allocation remains within motor bounds");
    }

    static void Audit(FlightSettings settings)
    {
        var handling = UnityEngine.Object.FindAnyObjectByType<PackageHandling>();
        var rotors = handling.GetComponentsInChildren<DeliveryRotor>();
        Require(rotors.Length == 4, "Saved vehicle has four visual rotors");
        Require(handling.GetComponentsInChildren<Rigidbody>().Length == 1, "No nested drone rigid body");
        foreach (Vector3 mount in settings.rotorPositions)
            Require(rotors.Any(r => Vector3.Distance(handling.transform.InverseTransformPoint(r.transform.position), mount) < .001f), "Force mount matches saved rotor centre " + mount);
        var lines = new List<string> { "Reference assumptions: mass=4kg; package=1kg; inertia=(1.6,2.4,1.6) kg m^2; no hardware calibration." };
        foreach (var collider in handling.GetComponentsInChildren<Collider>())
            lines.Add($"Collider {collider.name} {collider.GetType().Name} bounds={collider.bounds}");
        foreach (var rotor in rotors) lines.Add($"Rotor {handling.transform.InverseTransformPoint(rotor.transform.position)} visualSpeed={rotor.speed}");
        lines.Add($"Package mount local={handling.transform.InverseTransformPoint(handling.packageMount.position)} pickupRadius={handling.pickupRadius}");
        lines.Add($"Loaded thrust-to-weight={4 * settings.MaximumThrust / ((settings.mass + settings.packageMass) * Physics.gravity.magnitude)}");
        File.WriteAllLines(Path.Combine(Output, "geometry.txt"), lines);
    }

    static void IntegratorChecks(FlightSettings settings)
    {
        var test = new GameObject("Analytic rigid body");
        try
        {
            test.transform.position = new Vector3(-300, 100, -300);
            Rigidbody body = test.AddComponent<Rigidbody>();
            body.mass = 4; body.linearDamping = body.angularDamping = 0;
            body.useGravity = true;
            Physics.Simulate(.005f);
            Near(body.linearVelocity.y, -.04905f, .00001f, "Analytic gravity velocity");
            body.useGravity = false;
            body.linearVelocity = Vector3.zero;
            body.AddForce(Vector3.right * 8);
            Physics.Simulate(.005f);
            Near(body.linearVelocity.x, .01f, .00001f, "Force/mass acceleration");
            body.inertiaTensorRotation = Quaternion.identity;
            body.inertiaTensor = new Vector3(1, 2, 3);
            body.angularVelocity = Vector3.zero;
            body.AddTorque(Vector3.up * 4);
            Physics.Simulate(.005f);
            Near(body.angularVelocity.y, .01f, .00001f, "Analytic torque/inertia and +Y yaw sign");
            body.rotation = Quaternion.identity;
            body.inertiaTensorRotation = Quaternion.identity;
            body.inertiaTensor = new Vector3(1, 2, 3);
            body.angularVelocity = new Vector3(.1f, .2f, -.3f);
            Vector3 before = body.angularVelocity;
            Physics.Simulate(.001f);
            Vector3 after = test.transform.InverseTransformDirection(body.angularVelocity);
            // PhysX's world-constant angular velocity still changes body components as the body turns.
            Vector3 actual = (after - before) / .001f;
            Vector3 euler = -Vector3.Cross(before, Vector3.Scale(new Vector3(1, 2, 3), before));
            euler = new Vector3(euler.x, euler.y / 2, euler.z / 3);
            Require(settings.supplyGyroscopicTerm ? actual.magnitude < .005f : (actual - euler).magnitude < .005f,
                "Off-axis PhysX gyro behavior agrees with configured compensation: " + actual);
        }
        finally { UnityEngine.Object.DestroyImmediate(test); }
    }

    static PhysicsFlightController SimpleFlight(FlightSettings settings)
    {
        var root = new GameObject("Protocol fixture drone");
        root.transform.position = new Vector3(-250, 50, -250);
        root.AddComponent<BoxCollider>().size = new Vector3(.8f, .3f, 1.1f);
        var flight = root.AddComponent<PhysicsFlightController>();
        flight.ManualStepping = true;
        flight.Initialize(settings);
        return flight;
    }

    static void ProtocolChecks(FlightSettings settings)
    {
        var flight = SimpleFlight(settings);
        try
        {
            double now = DroneTelemetryPublisher.UtcSeconds();
            for (int i = 0; i < 110; i++) { flight.Step(.005f, now); Physics.Simulate(.005f); }
            Require(flight.Stopped, "Protocol starts from measured settled hover");
            var bridge = flight.gameObject.AddComponent<PhysicsFlightBridge>();
            bridge.Initialize();
            var command = new PhysicsFlightBridge.Command {
                schema_version = 1, unity_session_id = bridge.Session, reset_sequence = bridge.ResetSequence,
                sequence = 1, mode = "HOLD", issued_utc_s = now, expires_utc_s = now + .2, stop_sequence = 1,
                target = new[] { -250f, -250f, 50f }, velocity = new[] { 0f, 0f, 0f }, heading = new[] { 0f, -1f, 0f }
            };
            bridge.Receive(JsonUtility.ToJson(command), now);
            Require(bridge.Capture(now).stopped && bridge.Capture(now).stop_sequence == 1, "Explicit HOLD has matching measured stop identity");
            command.sequence = 2; command.mode = "VELOCITY"; command.velocity[0] = .5f;
            bridge.Receive(JsonUtility.ToJson(command), now);
            Require(flight.Mode == "HOLD", "Travel without matching restart rejected");
            command.sequence = 3; command.restart_stop_sequence = 1;
            bridge.Receive(JsonUtility.ToJson(command), now);
            Require(flight.Mode == "VELOCITY", "Matching fresh restart accepted");
            command.sequence = 2; command.mode = "HOLD";
            bridge.Receive(JsonUtility.ToJson(command), now);
            Require(flight.Mode == "VELOCITY", "Old HOLD cannot cancel newer travel");
            command.sequence = 4; command.unity_session_id = "old_session";
            bridge.Receive(JsonUtility.ToJson(command), now);
            Require(flight.Mode == "VELOCITY", "Wrong-session HOLD ignored");
            bridge.CheckAuthorization(now + .201);
            Require(flight.Mode == "HOLD" && flight.State == "BRAKING", "Wall expiry starts braking without cutting motors");
            command.sequence = 5; command.unity_session_id = bridge.Session; command.stop_sequence = 5;
            command.issued_utc_s = now + .201; command.expires_utc_s = now + .401;
            bridge.Receive(JsonUtility.ToJson(command), now + .201);
            Require(bridge.Capture(now).stop_sequence == 5, "New explicit HOLD reidentifies an expiry stop");
            command.sequence = 6; command.target = new float[] { -250, -250 };
            bridge.Receive(JsonUtility.ToJson(command), now + .201);
            Require(bridge.Capture(now).accepted_sequence == 6 && flight.Mode == "HOLD", "Incomplete command vector rejected visibly");
            int reset = bridge.ResetSequence;
            flight.ResetFlight();
            Require(bridge.ResetSequence == reset + 1 && bridge.Capture(now).accepted_sequence == 0, "Reset invalidates command and stop identities");
            command.sequence = 7; command.reset_sequence = reset; command.mode = "VELOCITY";
            bridge.Receive(JsonUtility.ToJson(command), now + .201);
            Require(bridge.Capture(now).accepted_sequence == 0, "Pre-reset command cannot restart");
            flight.Brake("timeout_fixture");
            flight.Step(.005f, now + 6);
            Require(flight.State == "FAULT", "Physical STOP wall timeout latches fault");
            Require(!flight.SetIntent("VELOCITY", flight.Target, Vector3.right, Vector3.right), "Latched fault rejects travel");
        }
        finally { UnityEngine.Object.DestroyImmediate(flight.gameObject); }
    }

    static void CollisionChecks(FlightSettings settings)
    {
        foreach (string kind in new[] { "body", "rotor", "thin_translation", "intermediate_yaw" })
        {
            var flight = SimpleFlight(settings);
            var obstacle = new GameObject("Collision-positive " + kind);
            try
            {
                Vector3 start = flight.Body.position;
                obstacle.transform.position = start + Vector3.up * 10;
                var box = obstacle.AddComponent<BoxCollider>();
                box.size = Vector3.one * .02f;
                var observer = new FlightContactObserver(flight);
                observer.Check();
                if (kind == "body") obstacle.transform.position = start;
                if (kind == "rotor") obstacle.transform.position = flight.transform.TransformPoint(settings.rotorPositions[0]);
                if (kind == "thin_translation")
                {
                    obstacle.transform.position = start + Vector3.right * 2;
                    box.size = new Vector3(.01f, 5, 5);
                    flight.Body.position = start + Vector3.right * 4;
                }
                if (kind == "intermediate_yaw")
                {
                    obstacle.transform.position = start + new Vector3(0, .23f, 1.6f);
                    flight.Body.rotation = Quaternion.Euler(0, 90, 0);
                }
                Physics.SyncTransforms(); observer.Check();
                Require(flight.State == "FAULT", "Conservative contact observer detects " + kind);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(obstacle);
                UnityEngine.Object.DestroyImmediate(flight.gameObject);
            }
        }
    }

    public static void RunYawStop()
    {
        Directory.CreateDirectory(Output);
        checks.Clear();
        var previousMode = Physics.simulationMode;
        float previousStep = Time.fixedDeltaTime;
        try
        {
            EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
            var settings = LoadSettings();
            Physics.simulationMode = SimulationMode.Script;
            foreach (float dt in new[] { .005f, .0025f })
            foreach (bool loaded in new[] { false, true })
                FlightChecks(settings, dt, loaded, 0, true);
            File.WriteAllLines(Path.Combine(Output, "yaw-stop-checks.txt"), checks);
            Debug.Log("PHYSICS_YAW_STOP_CHECKS_PASS");
        }
        catch (Exception error)
        {
            File.WriteAllLines(Path.Combine(Output, "yaw-stop-checks.txt"), checks.Concat(new[] { "FAILED " + error }));
            throw;
        }
        finally { Physics.simulationMode = previousMode; Time.fixedDeltaTime = previousStep; }
    }

    static void SensorOwnershipChecks(PhysicsFlightController flight, DeliveryPackage package)
    {
        var drone = flight.gameObject;
        // FlightChecks removes course execution. Restore metadata providers only
        // for this synchronous Edit-mode sensor check; none of them are started.
        var course = drone.AddComponent<WarehouseCourse>();
        course.enabled = false;
        course.drone = drone.GetComponent<PackageHandling>();
        course.package = package;
        var publisher = drone.GetComponent<DroneCameraPublisher>();
        bool addedPublisher = publisher == null;
        if (addedPublisher) publisher = drone.AddComponent<DroneCameraPublisher>();
        publisher.enabled = false;
        var lidar = drone.GetComponent<FixedLidar>();
        bool addedLidar = lidar == null;
        if (addedLidar) lidar = drone.AddComponent<FixedLidar>();
        bool addedMount = lidar.Mount == null;
        GameObject probe = null;
        try
        {
            var geometry = publisher.CaptureSelfGeometry(DroneCameraMessages.UtcStamp());
            var renderer = package.GetComponentInChildren<Renderer>();
            Vector3 low = DroneRosFrames.ToRosWorld(renderer.bounds.min);
            Vector3 high = DroneRosFrames.ToRosWorld(renderer.bounds.max);
            bool covered = false;
            for (int i = 0; i < geometry.self_min.Length; i++)
            {
                var bounds = new Bounds();
                bounds.SetMinMax(geometry.self_min[i] - Vector3.one * .001f, geometry.self_max[i] + Vector3.one * .001f);
                covered |= bounds.Contains(low) && bounds.Contains(high);
            }
            Require(covered, "Camera self geometry includes the separate jointed payload");

            // Put an owned probe in the scanner's view. Its own kinematic body
            // prevents it changing aircraft/load inertia. No simulation step runs
            // before the probe and any fixture-only mount are removed.
            probe = new GameObject("Jointed payload sensor-ownership probe");
            probe.transform.SetParent(package.transform, true);
            probe.transform.position = drone.transform.TransformPoint(new Vector3(0, .85f, -2));
            probe.AddComponent<Rigidbody>().isKinematic = true;
            probe.AddComponent<BoxCollider>().size = new Vector3(.4f, 1, .4f);
            const int returnOffset = 16 * 128 * 16 + 12;
            Require(lidar.CaptureSector(0).Cloud.data[returnOffset] == 3,
                "LiDAR classifies a return from the separate held assembly as self");
            probe.transform.SetParent(null, true);
            Require(lidar.CaptureSector(0).Cloud.data[returnOffset] == 1,
                "LiDAR keeps the same unowned return occupied");
        }
        finally
        {
            if (probe != null) UnityEngine.Object.DestroyImmediate(probe);
            if (addedMount && lidar.Mount != null) UnityEngine.Object.DestroyImmediate(lidar.Mount.gameObject);
            if (addedLidar) UnityEngine.Object.DestroyImmediate(lidar);
            if (addedPublisher) UnityEngine.Object.DestroyImmediate(publisher);
            UnityEngine.Object.DestroyImmediate(course);
        }
    }

    static void FlightChecks(FlightSettings settings, float dt, bool loaded, int repeat, bool interruptedYawOnly = false)
    {
        var original = UnityEngine.Object.FindObjectsByType<PackageHandling>(FindObjectsSortMode.None).First(p => p.GetComponent<WarehouseCourse>() != null);
        var drone = UnityEngine.Object.Instantiate(original.gameObject);
        DeliveryPackage package = null;
        try
        {
            foreach (var behavior in drone.GetComponentsInChildren<MonoBehaviour>()) behavior.enabled = false;
            drone.transform.SetPositionAndRotation(new Vector3(-200, 20, -200), Quaternion.identity);
            UnityEngine.Object.DestroyImmediate(drone.GetComponent<HardcodedWarehouseFlight>());
            UnityEngine.Object.DestroyImmediate(drone.GetComponent<WarehouseCourse>());
            var flight = drone.AddComponent<PhysicsFlightController>();
            flight.ManualStepping = true;
            flight.Initialize(settings);
            var handling = drone.GetComponent<PackageHandling>();
            Require(handling.GetComponent<PhysicsFlightController>() == flight && flight.Initialized,
                $"Fixture selects initialized force controller: added={flight.GetEntityId()} found={handling.GetComponent<PhysicsFlightController>()?.GetEntityId()} initialized={flight.Initialized} settings={settings}");
            Vector3 anchor = drone.transform.position;
            if (loaded)
            {
                var source = original.GetComponent<WarehouseCourse>().package;
                package = UnityEngine.Object.Instantiate(source);
                Require(flight.Initialized, "Instantiating payload preserves initialized controller");
                package.transform.SetPositionAndRotation(handling.packageMount.position - Vector3.up * .15f, Quaternion.identity);
                var body = package.GetComponent<Rigidbody>();
                body.mass = settings.packageMass;
                body.isKinematic = false; body.useGravity = true;
                handling.gripper.Close();
                Vector3 jaw = handling.gripper.leftJaw.localPosition;
                jaw.x = -handling.gripper.closedWidth;
                handling.gripper.leftJaw.localPosition = jaw;
                Require(handling.GetComponent<PhysicsFlightController>() == flight && flight.Initialized, "Grasp uses initialized force controller");
                var intrusion = new GameObject("Structural intrusion fixture");
                intrusion.transform.SetParent(drone.transform, true);
                intrusion.transform.position = package.transform.position;
                intrusion.AddComponent<BoxCollider>().size = Vector3.one * .1f;
                Physics.SyncTransforms();
                Require(!handling.TryCompleteGrasp(package), "Grasp intersecting structural solids is rejected");
                UnityEngine.Object.DestroyImmediate(intrusion);
                Physics.SyncTransforms();
                Require(handling.TryCompleteGrasp(package), "Physical grasp accepted at actual mount pose");
                Require(package.transform.parent != handling.packageMount && !body.isKinematic,
                    $"Payload remains separate dynamic body: parent={package.transform.parent} kinematic={body.isKinematic} flight={handling.GetComponent<PhysicsFlightController>()?.Initialized}");
                if (repeat == 0 && dt == .005f && !interruptedYawOnly) SensorOwnershipChecks(flight, package);
            }
            Physics.SyncTransforms();
            if (repeat == 0 && dt == .005f)
                checks.Add($"ATTITUDE_ENVELOPE sampled yaw/15deg tilt loaded={loaded}: " + DepthEnvelopeAudit.FlightAttitudeEnvelope(drone, package != null ? package.gameObject : null));
            double startWall = DroneTelemetryPublisher.UtcSeconds();
            int steps = 0;
            bool checkingYaw = false;
            float yawSettledSeconds = 0;
            var trace = new List<string> { "time,x,y,z,vx,vy,vz,motor0,mass,upY,state,yawError,angularSpeed" };
            Action<float> advance = duration => {
                for (int i = 0; i < Mathf.RoundToInt(duration / dt); i++)
                {
                    flight.Step(dt, startWall); // Offline analytic run: no transport clock is being exercised.
                    Physics.Simulate(dt);
                    float headingError = Vector3.Angle(Vector3.ProjectOnPlane(flight.Body.rotation * Vector3.back, Vector3.up), flight.Heading);
                    if (checkingYaw)
                        yawSettledSeconds = headingError <= 2 && flight.Body.angularVelocity.magnitude <= 2 * Mathf.Deg2Rad
                            ? yawSettledSeconds + dt : 0;
                    Vector3 horizontalVelocity = Vector3.ProjectOnPlane(flight.Body.linearVelocity, Vector3.up);
                    if (horizontalVelocity.magnitude > 2.01f || Mathf.Abs(flight.Body.linearVelocity.y) > .51f ||
                        Vector3.Angle(drone.transform.up, Vector3.up) > 15.5f || Mathf.Abs(flight.Body.angularVelocity.y) > 45.5f * Mathf.Deg2Rad)
                        throw new InvalidOperationException($"Measured speed/tilt/yaw limit exceeded: horizontal={horizontalVelocity.magnitude} vertical={flight.Body.linearVelocity.y} tilt={Vector3.Angle(drone.transform.up, Vector3.up)} yawRate={flight.Body.angularVelocity.y * Mathf.Rad2Deg}");
                    if (steps++ % 100 == 0)
                    {
                        Vector3 p = flight.Body.position, v = flight.Body.linearVelocity;
                        trace.Add($"{steps * dt},{p.x},{p.y},{p.z},{v.x},{v.y},{v.z},{flight.MotorSpeeds[0]},{flight.Body.mass},{drone.transform.up.y},{flight.State},{headingError},{flight.Body.angularVelocity.magnitude * Mathf.Rad2Deg}");
                        File.WriteAllLines(Path.Combine(Output, "latest-flight.csv"), trace);
                    }
                    if (flight.State == "FAULT") throw new InvalidOperationException("Flight fault: " + flight.Reason);
                }
            };
            advance(5);
            if (interruptedYawOnly)
            {
                foreach (float interruptAt in new[] { .7f, 2.7f, 2.8f })
                {
                    Require(flight.Stopped, "Interrupted-yaw fixture starts physically stopped");
                    Vector3 nextHeading = Quaternion.AngleAxis(-90, Vector3.up) *
                        Vector3.ProjectOnPlane(flight.Body.rotation * Vector3.back, Vector3.up).normalized;
                    Require(flight.SetIntent("YAW", flight.Target, Vector3.zero, nextHeading), "Interrupted-yaw intent accepted");
                    advance(interruptAt);
                    Require(Mathf.Abs(flight.Body.angularVelocity.y) > .1f, "Yaw is still physically moving when HOLD arrives");
                    flight.Brake("interrupted_yaw_stop");
                    advance(5);
                    Require(flight.Stopped, $"Interrupted yaw settles loaded={loaded} dt={dt} interruptAt={interruptAt}");
                }
                return;
            }
            float hoverMax = 0;
            for (int second = 0; second < 20; second++)
            { advance(1); hoverMax = Mathf.Max(hoverMax, Vector3.Distance(flight.Body.position, anchor)); }
            Require(hoverMax <= .1f, $"Hover loaded={loaded} dt={dt} repeat={repeat} maxError={hoverMax}");
            Require(flight.SetIntent("POSITION", anchor + Vector3.right * 5, Vector3.zero, Vector3.back), "Position intent accepted");
            advance(20);
            float stepError = Vector3.Distance(flight.Body.position, anchor + Vector3.right * 5);
            Require(stepError <= .1f, $"Five-metre step loaded={loaded} dt={dt} error={stepError}");
            tracking.Add(new TrackingMeasurement { loaded = loaded, dt = dt, error = stepError });
            flight.Brake("fixture_stop"); advance(5);
            Require(flight.Stopped, "Physical stopped after position leg");
            Require(flight.SetIntent("YAW", flight.Target, Vector3.zero, Vector3.right), "Stopped yaw accepted");
            checkingYaw = true;
            advance(5);
            checkingYaw = false;
            Require(yawSettledSeconds >= .5f - dt * .01f,
                $"Ninety-degree yaw settles for final 0.5s within 5s loaded={loaded} dt={dt} settled={yawSettledSeconds} angularSpeed={flight.Body.angularVelocity.magnitude * Mathf.Rad2Deg}");
            foreach (float speed in new[] { .5f, 1f, 2f })
            {
                flight.Brake("before_speed"); advance(5);
                Require(flight.SetIntent("VELOCITY", flight.Target, Vector3.right * speed, Vector3.right), "Velocity intent accepted");
                advance(5);
                Vector3 stopStart = flight.Body.position;
                float measuredSpeed = flight.Body.linearVelocity.magnitude;
                flight.Brake("speed_stop");
                float stopSeconds = 0;
                while (!flight.Stopped && stopSeconds < 5) { advance(dt); stopSeconds += dt; }
                Require(flight.Stopped, $"Brake from {speed}m/s loaded={loaded} within five simulation seconds");
                float distance = Vector3.Distance(stopStart, flight.Body.position);
                checks.Add($"MEASURE speed={speed} actual={measuredSpeed} loaded={loaded} dt={dt} repeat={repeat} stop_distance={distance} stop_seconds={stopSeconds}");
                brakes.Add(new BrakeMeasurement { loaded = loaded, repeat = repeat, dt = dt, requested_speed = speed,
                    actual_speed = measuredSpeed, distance = distance, seconds = stopSeconds });
                Require(distance < 6 && flight.SaturationSeconds < 1, "Reserved stopping volume and motor headroom");
            }
            if (loaded)
            {
                Require(flight.SetIntent("POSITION", flight.Body.position + Vector3.right * 5, Vector3.zero, Vector3.back), "Moving release leg accepted");
                advance(1);
                var joint = package.GetComponent<FixedJoint>();
                float jointError = Vector3.Distance(package.transform.TransformPoint(joint.anchor), drone.transform.TransformPoint(joint.connectedAnchor));
                Require(jointError <= .01f && handling.HasPackage, $"Retained payload joint error={jointError}");
                var body = package.GetComponent<Rigidbody>();
                Vector3 velocity = body.linearVelocity, angular = body.angularVelocity;
                Require(velocity.magnitude > .1f && angular.magnitude > .05f, "Release fixture has translation and rotation");
                Require(Vector3.Distance(velocity, flight.Body.GetPointVelocity(body.worldCenterOfMass)) <= .03f, "Payload velocity agrees with rigid capture point");
                var obstacle = new GameObject("Load contact positive fixture");
                obstacle.transform.position = body.position;
                obstacle.AddComponent<BoxCollider>().size = Vector3.one * .02f;
                Physics.SyncTransforms();
                new FlightContactObserver(flight).Check();
                Require(flight.State == "FAULT", "External carried-load conflict fails flight independently");
                UnityEngine.Object.DestroyImmediate(obstacle);
                package.Release();
                Require(Vector3.Distance(velocity, body.linearVelocity) < .000001f && Vector3.Distance(angular, body.angularVelocity) < .000001f,
                    "Release preserves measured payload velocity and angular motion");
            }
        }
        finally
        {
            if (package != null) UnityEngine.Object.DestroyImmediate(package.gameObject);
            UnityEngine.Object.DestroyImmediate(drone);
        }
    }
}
