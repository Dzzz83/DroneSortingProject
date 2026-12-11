using System;
using System.IO;
using DroneDelivery;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Observe real ROS bench commands and physical outcomes; never inject flight packets.</summary>
[InitializeOnLoad]
public static class PhysicsFlightRosChecks
{
    const string Running = "Drone.PhysicsRosChecks";
    static StreamWriter trace;
    static double started;
    static int lastFrame = -1;
    static bool ready, gripperClosing, pickupStarted;
    static bool loadGeometryChecked, loadGeometryComplete;
    static string Output => Environment.GetEnvironmentVariable("PHYSICS_OUTPUT")
        ?? throw new InvalidOperationException("Set PHYSICS_OUTPUT to a fresh report directory.");

    static readonly PhysicsVerificationSession session = new PhysicsVerificationSession(
        Running, ResetState, () => Finish(1, "CANCELLED Play stopped before ROS verification completed"),
        () => SessionState.GetBool(Running + ".StartBench", false));

    static void ResetState()
    {
        try { trace?.Dispose(); }
        finally
        {
            trace = null;
            started = 0;
            lastFrame = -1;
            ready = gripperClosing = pickupStarted = false;
            loadGeometryChecked = loadGeometryComplete = false;
            SessionState.SetBool(Running + ".StartBench", false);
            SessionState.SetBool(Running + ".Warming", false);
        }
    }

    [Serializable] sealed class Observation
    {
        public PhysicsFlightBridge.Sample flight;
        public bool collision, attached, yaw_acceleration_limited, ready;
        public bool sensing_workload, load_geometry_checked, load_self_geometry_complete;
        public float joint_error_m;
        public string contact;
    }

    static PhysicsFlightRosChecks() => EditorApplication.update += Tick;

    public static void Begin()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode || EditorSceneManager.GetActiveScene().isDirty)
            throw new InvalidOperationException("Save scene edits and stop Play first.");
        Directory.CreateDirectory(Output);
        if (File.Exists(Path.Combine(Output, "unity-physical.jsonl")) || File.Exists(Path.Combine(Output, "ros-checks.done")))
            throw new InvalidOperationException("Use a fresh report directory.");
        session.Begin(false);
        SessionState.SetBool(Running + ".Sensing", false);
        SessionState.SetBool(Running + ".Warming", true);
        SessionState.SetBool(Running + ".Loaded", false);
        try
        {
            // Warm without commands before starting physics/authorization clocks.
            EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
            EditorApplication.ExecuteMenuItem("Window/General/Game");
            EditorApplication.isPlaying = true;
        }
        catch (Exception error)
        {
            Debug.LogException(error);
            Finish(1, "FAILED " + error);
        }
    }

    public static void BeginLoaded()
    {
        Begin();
        SessionState.SetBool(Running + ".Loaded", true);
    }

    public static void BeginSensing()
    {
        Begin();
        SessionState.SetBool(Running + ".Sensing", true);
    }

    public static void BeginLoadedSensing()
    {
        BeginLoaded();
        SessionState.SetBool(Running + ".Sensing", true);
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void ConfigureNetwork()
    {
        if (SessionState.GetBool(Running, false))
            ROSConnection.GetOrCreateInstance().ConnectOnStart = !SessionState.GetBool(Running + ".Warming", false);
    }

    static void Tick()
    {
        if (!SessionState.GetBool(Running, false)) return;
        if (SessionState.GetBool(Running + ".StartBench", false) && !EditorApplication.isPlayingOrWillChangePlaymode)
        {
            try
            {
                SessionState.SetBool(Running + ".StartBench", false);
                SessionState.SetBool("Drone.PhysicsBench", true);
                EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
                EditorApplication.isPlaying = true;
            }
            catch (Exception error) { Debug.LogException(error); Finish(1, "FAILED " + error); }
            return;
        }
        if (!EditorApplication.isPlaying ||
            Time.frameCount < 3 || lastFrame == Time.frameCount) return;
        lastFrame = Time.frameCount;
        try
        {
            if (SessionState.GetBool(Running + ".Warming", false))
            {
                if (started == 0)
                {
                    started = EditorApplication.timeSinceStartup;
                    Application.runInBackground = true;
                    QualitySettings.vSyncCount = 0;
                    Application.targetFrameRate = 60;
                    foreach (var view in UnityEngine.Object.FindObjectsByType<WarehouseCourseViews>())
                        view.SelectView(1);
                }
                if (EditorApplication.timeSinceStartup - started > 60)
                    throw new TimeoutException("Renderer warm-up exceeded 60 wall seconds.");
                if (EditorApplication.timeSinceStartup - started < 10 || Time.frameCount < 120) return;
                SessionState.SetBool(Running + ".Warming", false);
                SessionState.SetBool(Running + ".StartBench", true);
                EditorApplication.isPlaying = false;
                return;
            }
            var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
            var handling = course.drone;
            var flight = handling.GetComponent<PhysicsFlightController>();
            var bridge = handling.GetComponent<PhysicsFlightBridge>();
            bool sensing = SessionState.GetBool(Running + ".Sensing", false);
            if (flight == null || bridge == null || !flight.Initialized)
                throw new InvalidOperationException("Physics profile did not initialize.");
            if (trace == null)
            {
                trace = new StreamWriter(new FileStream(Path.Combine(Output, "unity-physical.jsonl"), FileMode.CreateNew));
                started = DroneTelemetryPublisher.UtcSeconds();
                Application.runInBackground = true;
                QualitySettings.vSyncCount = 0;
                Application.targetFrameRate = 60;
                if (!sensing)
                {
                    foreach (var camera in handling.GetComponents<DroneCameraPublisher>()) camera.enabled = false;
                    foreach (var lidar in handling.GetComponents<FixedLidar>()) lidar.enabled = false;
                }
            }
            double now = DroneTelemetryPublisher.UtcSeconds();
            bool loaded = SessionState.GetBool(Running + ".Loaded", false);
            float jointError = 0;
            if (handling.HasPackage)
            {
                var body = handling.HeldPackage.GetComponent<Rigidbody>();
                var joint = handling.HeldPackage.GetComponent<FixedJoint>();
                if (body.isKinematic || joint == null || joint.connectedBody != flight.Body)
                    throw new InvalidOperationException("Load is not a separate physical jointed body.");
                Vector3 loadAnchor = body.position + body.rotation * Vector3.Scale(joint.anchor, body.transform.lossyScale);
                Vector3 aircraftAnchor = flight.Body.position + flight.Body.rotation * joint.connectedAnchor;
                jointError = Vector3.Distance(loadAnchor, aircraftAnchor);
                if (jointError > .01f) throw new InvalidOperationException("Load joint error exceeds 0.01 m.");
                if (sensing && !loadGeometryChecked)
                {
                    loadGeometryComplete = SelfGeometryCoversLoad(handling);
                    loadGeometryChecked = true;
                }
            }
            trace.WriteLine(JsonUtility.ToJson(new Observation {
                flight = bridge.Capture(now), collision = course.CollisionObserved,
                attached = handling.HasPackage, contact = course.ContactName,
                yaw_acceleration_limited = flight.YawAccelerationLimited,
                ready = ready, joint_error_m = jointError, sensing_workload = sensing,
                load_geometry_checked = loadGeometryChecked, load_self_geometry_complete = loadGeometryComplete
            }));
            trace.Flush();
            if (flight.State == "FAULT" || course.CollisionObserved)
                throw new InvalidOperationException("Physical fault/contact: " + flight.Reason + "/" + course.ContactName);
            if (now - started > 240) throw new TimeoutException("ROS bench observer exceeded 240 wall seconds.");
            if (!ready)
            {
                if (!flight.Stopped) return;
                if (loaded)
                {
                    if (!gripperClosing) { handling.gripper.Close(); gripperClosing = true; return; }
                    if (!handling.gripper.AtTarget) return;
                    if (!pickupStarted)
                    {
                        // Fixture initialization only, before readiness or measured motion.
                        var body = course.package.GetComponent<Rigidbody>();
                        course.package.transform.SetPositionAndRotation(
                            handling.packageMount.position - Vector3.up * .15f, handling.packageMount.rotation);
                        body.position = course.package.transform.position;
                        body.rotation = handling.packageMount.rotation;
                        body.linearVelocity = body.angularVelocity = Vector3.zero;
                        Physics.SyncTransforms();
                        if (!handling.PickUpPackage()) throw new InvalidOperationException("Fixture pickup did not start.");
                        pickupStarted = true;
                        return;
                    }
                    if (handling.IsBusy) return;
                    if (!handling.HasPackage) throw new InvalidOperationException("Fixture pickup did not attach.");
                }
                ready = true;
                File.WriteAllText(Path.Combine(Output, "unity-ready"), bridge.Session);
            }
            if (ready && loaded && bridge.ResetSequence == 0 && !handling.HasPackage)
                throw new InvalidOperationException("Physical load lost before reset.");
            if (!File.Exists(Path.Combine(Output, "ros-checks.done"))) return;
            if (!bridge.Capture(now).stopped) throw new InvalidOperationException("Final physical stop is not confirmed.");
            if (sensing && loaded && (!loadGeometryChecked || !loadGeometryComplete))
                throw new InvalidOperationException("Sensing readiness failed: package-camera self geometry omits the physical load.");
            Finish(0, "PASS physical observer: no fault/contact and stopped at completion; see separate ROS checks.");
        }
        catch (Exception error) { Debug.LogException(error); Finish(1, "FAILED " + error); }
    }

    static bool SelfGeometryCoversLoad(PackageHandling handling)
    {
        // Audit only: known physical geometry never becomes external free-space
        // evidence. The actual publishers/mapper continue with their own data.
        var publisher = handling.GetComponent<DroneCameraPublisher>();
        var geometry = publisher.CaptureSelfGeometry(DroneCameraMessages.UtcStamp());
        bool sawRenderer = false;
        foreach (var renderer in handling.HeldPackage.GetComponentsInChildren<Renderer>())
        {
            if (!renderer.enabled || !renderer.gameObject.activeInHierarchy) continue;
            sawRenderer = true;
            Vector3 low = DroneRosFrames.ToRosWorld(renderer.bounds.min);
            Vector3 high = DroneRosFrames.ToRosWorld(renderer.bounds.max);
            bool covered = false;
            for (int i = 0; i < geometry.self_min.Length; i++)
            {
                var bounds = new Bounds();
                bounds.SetMinMax(geometry.self_min[i] - Vector3.one * .001f,
                    geometry.self_max[i] + Vector3.one * .001f);
                covered |= bounds.Contains(low) && bounds.Contains(high);
            }
            if (!covered) return false;
        }
        return sawRenderer;
    }

    static void Finish(int exit, string result)
    {
        session.Complete(exit, finalExit => File.WriteAllText(Path.Combine(Output, "unity-observer.txt"),
            finalExit != exit ? "FAILED session cleanup; see Editor log. " + result : result));
    }
}
