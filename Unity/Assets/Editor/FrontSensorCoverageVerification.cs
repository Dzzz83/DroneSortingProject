using System;
using System.Collections;
using System.IO;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Offline fixed-front rendered-depth captures; never movement permission.</summary>
[InitializeOnLoad]
public static class FrontSensorCoverageVerification
{
    const string Running = "FrontSensorCoverageVerification.Running";
    static IEnumerator routine;

    [Serializable]
    sealed class Record
    {
        public uint seconds, nanoseconds;
        public int width, height;
        public Vector3 position, root;
        public Quaternion rotation, body_rotation;
        public double[] intrinsics;
        public bool loaded;
        public float unity_yaw_degrees;
        public DroneCameraPublisher.SelfGeometry self_geometry;
    }

    static FrontSensorCoverageVerification()
    {
        EditorApplication.update += Tick;
        EditorApplication.playModeStateChanged += OnPlayModeChanged;
    }

    public static void Begin()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Stop Play first.");
        string output = Environment.GetEnvironmentVariable("FRONT_SENSOR_OUTPUT");
        if (string.IsNullOrEmpty(output) || Directory.Exists(output))
            throw new InvalidOperationException("FRONT_SENSOR_OUTPUT must name a new directory.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        TwoWarehouseCourseBuilder.Verify();
        SessionState.SetBool(Running, true);
        EditorApplication.isPlaying = true;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void DisableNetwork()
    {
        if (SessionState.GetBool(Running, false))
            ROSConnection.GetOrCreateInstance().ConnectOnStart = false;
    }

    static void OnPlayModeChanged(PlayModeStateChange state)
    {
        if (state != PlayModeStateChange.ExitingPlayMode) return;
        captureScheduler.Cancel();
        SessionState.SetBool(Running,false);
        (routine as IDisposable)?.Dispose();
        routine = null;
    }

    static readonly RenderedCaptureScheduler captureScheduler = new RenderedCaptureScheduler();

    static void Tick()
    {
        if (!EditorApplication.isPlaying || !(SessionState.GetBool(Running, false)))
        {
            captureScheduler.Cancel();
            return;
        }
        captureScheduler.Queue(Advance,
            () => EditorApplication.isPlaying && (SessionState.GetBool(Running, false)),
            error => { Debug.LogException(error); Finish(1); });
    }

    static void Advance()
    {
        if (!SessionState.GetBool(Running, false) || !EditorApplication.isPlaying) return;
        try
        {
            if (routine == null) routine = Capture();
            if (routine.MoveNext()) return;
            Finish(0);
        }
        catch (Exception error)
        {
            Debug.LogException(error);
            Finish(1);
        }
    }

    static void Finish(int code)
    {
        captureScheduler.Cancel();
        try { (routine as IDisposable)?.Dispose(); }
        finally
        {
            routine = null;
            SessionState.SetBool(Running, false);
            EditorApplication.isPlaying = false;
            if (Application.isBatchMode) EditorApplication.Exit(code);
        }
    }

    static IEnumerator Capture()
    {
        yield return null;
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var drone = course.drone;
        drone.GetComponent<DroneCameraPublisher>().enabled = false;
        drone.GetComponent<ForwardObstacleCamera>().enabled = false;
        drone.GetComponent<FixedLidar>().enabled = false;
        Application.runInBackground = true;
        var mount = new GameObject("FixtureFrontCamera");
        mount.transform.SetParent(drone.transform, false);
        mount.transform.localPosition = new Vector3(0, 0, -1.4f);
        mount.transform.localRotation = Quaternion.Euler(0, 180, 0);
        var sensor = mount.AddComponent<DroneRgbCamera>();
        // D455-class approximation: 87 degree horizontal pinhole at 848x480.
        float vertical = 2 * Mathf.Atan(Mathf.Tan(43.5f * Mathf.Deg2Rad) * 480 / 848) * Mathf.Rad2Deg;
        sensor.ConfigureLens(848, 480, vertical);
        var housing = GameObject.CreatePrimitive(PrimitiveType.Cube);
        housing.name = "FixtureFrontHousing";
        housing.transform.SetParent(mount.transform, false);
        housing.transform.localPosition = new Vector3(0, 0, -.025f);
        housing.transform.localScale = new Vector3(.124f, .029f, .026f);
        string output = Environment.GetEnvironmentVariable("FRONT_SENSOR_OUTPUT");
        Directory.CreateDirectory(output);
        using (var front = new RgbDepthCapture(sensor, .6f, 6f))
        using (var package = new RgbDepthCapture(DroneRgbCamera.EnsureOnDrone(drone.gameObject)))
        for (int loaded = 0; loaded < 2; loaded++)
        {
            if (loaded == 1)
            {
                drone.transform.position = course.package.transform.position -
                    (drone.packageMount.position - drone.transform.position) + Vector3.up * .15f;
                Physics.SyncTransforms();
                if (!drone.PickUpPackage()) throw new InvalidOperationException("Pickup did not start.");
                double deadline = EditorApplication.timeSinceStartup + 5;
                while (drone.IsBusy && EditorApplication.timeSinceStartup < deadline) yield return null;
                if (!drone.HasPackage) throw new InvalidOperationException("Package not attached.");
            }
            foreach (var root in new[] { new Vector3(34,3,50), new Vector3(34,3,55), new Vector3(42,3,104) })
            for (int heading = 0; heading < 8; heading++)
            {
                drone.transform.SetPositionAndRotation(root, Quaternion.Euler(0, heading * 45, 0));
                Physics.SyncTransforms();
                // These are fixture teleports, with an observation budget; not executed turns.
                double ready = EditorApplication.timeSinceStartup + 1.5;
                while (EditorApplication.timeSinceStartup < ready) yield return null;
                string folder = Path.Combine(output, $"loaded-{loaded}-y-{root.z}-heading-{heading}");
                Directory.CreateDirectory(folder);
                foreach (var source in new[] { "front", "package" })
                {
                    var camera = source == "front" ? sensor : DroneRgbCamera.EnsureOnDrone(drone.gameObject);
                    var stamp = DroneCameraMessages.UtcStamp();
                    var frame = (source == "front" ? front : package).Capture(false);
                    var bundle = DroneCameraMessages.BuildDepth(frame, camera.SensorCamera,
                        drone.transform.position, drone.transform.rotation, 0, stamp);
                    var pose = bundle.CameraPose.pose;
                    File.WriteAllBytes(Path.Combine(folder, source + ".depth.f32"), bundle.Depth.data);
                    File.WriteAllText(Path.Combine(folder, source + ".json"), JsonUtility.ToJson(new Record {
                        seconds = stamp.sec, nanoseconds = stamp.nanosec, width = frame.Width, height = frame.Height,
                        position = new Vector3((float)pose.position.x, (float)pose.position.y, (float)pose.position.z),
                        rotation = new Quaternion((float)pose.orientation.x, (float)pose.orientation.y,
                            (float)pose.orientation.z, (float)pose.orientation.w),
                        root = DroneRosFrames.ToRosWorld(root),
                        body_rotation = DroneRosFrames.ToRosBodyRotation(drone.transform.rotation),
                        loaded = loaded == 1, unity_yaw_degrees = heading * 45,
                        intrinsics = bundle.Calibration.K,
                        self_geometry = drone.GetComponent<DroneCameraPublisher>().CaptureSelfGeometry(stamp)
                    }));
                    yield return null;
                }
            }
        }
        Debug.Log("FRONT_SENSOR_CAPTURE_COMPLETE fixture only, no autonomous flight");
    }
}
