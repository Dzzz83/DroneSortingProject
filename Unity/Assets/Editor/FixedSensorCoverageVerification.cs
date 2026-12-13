using System;
using System.Collections;
using System.IO;
using DroneDelivery;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Offline measurements of fixed sensing geometry, never a flight controller.</summary>
[InitializeOnLoad]
public static class FixedSensorCoverageVerification
{
    const string Running = "FixedSensorCoverageVerification.Running";
    const string GeometryOnly = "FixedSensorCoverageVerification.GeometryOnly";
    const string YawStudy = "FixedSensorCoverageVerification.YawStudy";
    const string Live = "FixedSensorCoverageVerification.Live";
    static IEnumerator routine;
    static double liveStarted;

    [Serializable]
    sealed class CameraRecord
    {
        public uint seconds, nanoseconds;
        public Vector3 position, root;
        public Quaternion rotation, body_rotation;
        public double[] intrinsics;
        public Vector3 gripper;
        public float capture_ms;
        public DroneCameraPublisher.SelfGeometry self_geometry;
        public float unity_yaw_degrees;
        public ClearanceCell[] clearance_cells;
    }

    [Serializable]
    sealed class ClearanceCell
    {
        public int x, y, z;
        public bool collider_interior;
        public string lidar, camera;
    }

    static FixedSensorCoverageVerification()
    {
        EditorApplication.update += Tick;
        EditorApplication.playModeStateChanged += OnPlayModeChanged;
    }

    public static void Begin()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Stop Play before coverage capture.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        TwoWarehouseCourseBuilder.Verify();
        SessionState.SetBool(Running, true);
        SessionState.SetBool(GeometryOnly, false);
        SessionState.SetBool(YawStudy, false);
        EditorApplication.isPlaying = true;
    }

    public static void BeginYawStudy()
    {
        Begin();
        SessionState.SetBool(YawStudy, true);
    }

    public static void BeginGeometry()
    {
        Begin();
        SessionState.SetBool(GeometryOnly, true);
    }

    public static void BeginLiveSmoke()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Stop Play first.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        TwoWarehouseCourseBuilder.Verify();
        SessionState.SetBool(Running, false);
        SessionState.SetBool(Live, true);
        liveStarted = 0;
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
        SessionState.SetBool(Live,false);
        (routine as IDisposable)?.Dispose();
        routine = null;
    }

    static readonly RenderedCaptureScheduler captureScheduler = new RenderedCaptureScheduler();

    static void Tick()
    {
        // Physics geometry checks and the live monitor do not acquire rendered frames here.
        if (SessionState.GetBool(Live,false) || SessionState.GetBool(GeometryOnly,false))
        {
            Advance();
            return;
        }
        if (!EditorApplication.isPlaying || !(SessionState.GetBool(Running, false) || SessionState.GetBool(Live, false)))
        {
            captureScheduler.Cancel();
            return;
        }
        captureScheduler.Queue(Advance,
            () => EditorApplication.isPlaying && (SessionState.GetBool(Running, false) || SessionState.GetBool(Live, false)),
            error => { Debug.LogException(error); Finish(1); });
    }

    static void Advance()
    {
        if (SessionState.GetBool(Live, false) && EditorApplication.isPlaying)
        {
            if (liveStarted == 0)
            {
                liveStarted = EditorApplication.timeSinceStartup;
                QualitySettings.vSyncCount = 0;
                Application.targetFrameRate = 60;
                Application.runInBackground = true;
            }
            if (EditorApplication.timeSinceStartup-liveStarted < 35) return;
            SessionState.SetBool(Live, false);
            Debug.Log("FIXED_SENSOR_LIVE_SMOKE_CAPTURE_COMPLETE (no mission or movement)");
            EditorApplication.isPlaying = false;
            if (Application.isBatchMode) EditorApplication.Exit(0);
            return;
        }
        if (!SessionState.GetBool(Running, false) || !EditorApplication.isPlaying) return;
        try
        {
            if (routine == null) routine = SessionState.GetBool(GeometryOnly,false) ? CheckGeometry() : Capture();
            if (routine.MoveNext()) return;
            Finish(0);
        }
        catch (Exception error)
        {
            Debug.LogException(error);
            Finish(1);
        }
    }

    static IEnumerator CheckGeometry()
    {
        yield return null;
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var drone = course.drone;
        drone.GetComponent<DroneCameraPublisher>().enabled = false;
        drone.GetComponent<ForwardObstacleCamera>().enabled = false;
        var lidar = drone.GetComponent<FixedLidar>();
        lidar.EnsureMount();
        lidar.enabled = false;
        drone.transform.SetPositionAndRotation(new Vector3(1000,3,1000),Quaternion.identity);
        var wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
        wall.transform.position = new Vector3(1000,3.85f,996);
        wall.transform.localScale = new Vector3(20,20,.2f);
        Physics.SyncTransforms();
        int offset = 16*128*16; // +1.45° elevation, forward azimuth.
        var cloud = lidar.CaptureSector(0).Cloud;
        if (cloud.data[offset+12] != 1 || Mathf.Abs(BitConverter.ToSingle(cloud.data,offset)-3.9f) > .01f)
            throw new InvalidOperationException("Known wall range is incorrect.");
        var blocker = GameObject.CreatePrimitive(PrimitiveType.Cube);
        blocker.name = "FixtureSelfBlocker";
        blocker.transform.SetParent(drone.transform,false);
        blocker.transform.localPosition = new Vector3(0,.85f,-2);
        blocker.transform.localScale = new Vector3(.4f,1,.4f);
        cloud = lidar.CaptureSector(0).Cloud;
        if (cloud.data[offset+12] != 3 || Mathf.Abs(BitConverter.ToSingle(cloud.data,offset)-1.8f) > .01f)
            throw new InvalidOperationException("Self return did not occlude the wall.");
        blocker.transform.localPosition = new Vector3(0,.85f,-.2f);
        blocker.transform.localScale = Vector3.one*.1f;
        cloud = lidar.CaptureSector(0).Cloud;
        if (cloud.data[offset+12] != 0)
            throw new InvalidOperationException("Too-near return was treated as clear.");
        UnityEngine.Object.DestroyImmediate(blocker);
        UnityEngine.Object.DestroyImmediate(wall);
        Debug.Log("FIXED_SENSOR_GEOMETRY_PASS known wall, self shadow, minimum range");
    }

    static void Finish(int result)
    {
        captureScheduler.Cancel();
        try { (routine as IDisposable)?.Dispose(); }
        finally
        {
            routine = null;
            SessionState.SetBool(Running, false);
            EditorApplication.isPlaying = false;
            if (Application.isBatchMode) EditorApplication.Exit(result);
        }
    }

    // Evaluation only: direct scene rays never enter the production map/planner.
    // Interior means a whole voxel fits in one known box collider. Renderer bounds,
    // padding and empty corners are deliberately excluded.
    static ClearanceCell[] ClassifyClearance(Transform drone, Camera camera, Vector3 lidar, bool loaded)
    {
        const float resolution = .25f;
        Vector3 root = DroneRosFrames.ToRosWorld(drone.position);
        var result = new System.Collections.Generic.List<ClearanceCell>();
        var boxes = drone.GetComponentsInChildren<BoxCollider>();
        for (int x = Mathf.FloorToInt((root.x-2.2f)/resolution); x <= Mathf.FloorToInt((root.x+2.2f)/resolution); x++)
        for (int y = Mathf.FloorToInt((root.y-2.2f)/resolution); y <= Mathf.FloorToInt((root.y+2.2f)/resolution); y++)
        for (int z = Mathf.FloorToInt((root.z-(loaded ? 1.51f : 1.26f))/resolution); z <= Mathf.FloorToInt((root.z+1.1f)/resolution); z++)
        {
            Vector3 centre = new Vector3((x+.5f)*resolution, (z+.5f)*resolution, (y+.5f)*resolution);
            bool interior = false;
            foreach (var box in boxes)
            {
                if (!box.enabled || !box.gameObject.activeInHierarchy) continue;
                bool contains = true;
                for (int corner = 0; corner < 8; corner++)
                {
                    Vector3 point = centre + new Vector3((corner&1) == 0 ? -.125f : .125f,
                        (corner&2) == 0 ? -.125f : .125f, (corner&4) == 0 ? -.125f : .125f);
                    Vector3 local = box.transform.InverseTransformPoint(point)-box.center;
                    Vector3 half = box.size*.5f;
                    contains &= Mathf.Abs(local.x) <= half.x && Mathf.Abs(local.y) <= half.y && Mathf.Abs(local.z) <= half.z;
                }
                if (contains) { interior = true; break; }
            }
            Vector3 lidarDelta = centre-lidar;
            bool lidarFov = lidarDelta.magnitude >= .3f && Mathf.Abs(lidarDelta.y) <=
                new Vector2(lidarDelta.x,lidarDelta.z).magnitude;
            Vector3 optical = camera.transform.InverseTransformPoint(centre);
            float tangent = Mathf.Tan(camera.fieldOfView*Mathf.Deg2Rad*.5f);
            bool cameraFov = optical.z >= .2f && optical.z <= 15 &&
                Mathf.Abs(optical.y) <= optical.z*tangent && Mathf.Abs(optical.x) <= optical.z*tangent*camera.aspect;
            result.Add(new ClearanceCell { x=x,y=y,z=z,collider_interior=interior,
                lidar=ClassifyLine(lidar,centre,lidarFov,drone),
                camera=ClassifyLine(camera.transform.position,centre,cameraFov,drone) });
        }
        return result.ToArray();
    }

    static string ClassifyLine(Vector3 origin, Vector3 centre, bool inFieldOfView, Transform drone)
    {
        if (!inFieldOfView) return "outside_fov_or_minimum_range";
        Vector3 delta = centre-origin;
        if (Physics.Raycast(origin,delta.normalized,out RaycastHit hit,delta.magnitude,
                Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore))
            return hit.collider.transform.IsChildOf(drone) ? "self_occlusion" : "external_occlusion";
        return "unsampled_or_resolution";
    }

    static IEnumerator Capture()
    {
        double ready = EditorApplication.timeSinceStartup+1;
        while (EditorApplication.timeSinceStartup < ready) yield return null;
        string output = Environment.GetEnvironmentVariable("FIXED_SENSOR_OUTPUT");
        if (string.IsNullOrEmpty(output) || Directory.Exists(output))
            throw new InvalidOperationException("FIXED_SENSOR_OUTPUT must name a new evidence directory.");
        Directory.CreateDirectory(output);
        Application.runInBackground = true;
        QualitySettings.vSyncCount = 0;
        Application.targetFrameRate = 60;
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var drone = course.drone;
        drone.GetComponent<DroneCameraPublisher>().enabled = false;
        drone.GetComponent<ForwardObstacleCamera>().enabled = false;
        var lidar = drone.GetComponent<FixedLidar>();
        lidar.EnsureMount();
        lidar.enabled = false;
        var camera = DroneRgbCamera.EnsureOnDrone(drone.gameObject);
        Vector3[] poses = {
            new Vector3(34,3,55), new Vector3(34,3,63), new Vector3(42,3,80),
            new Vector3(42,3,104), new Vector3(39,3,104), new Vector3(34,3,114),
            new Vector3(34,3,119.5f), new Vector3(34,1.6f,119.5f) };
        bool yawStudy = SessionState.GetBool(YawStudy, false);
        if (yawStudy) poses = new[] { new Vector3(34,3,50), new Vector3(34,3,55), new Vector3(42,3,104) };
        Vector3 expectedMount = FixedLidar.MountPosition;
        using (var capture = new RgbDepthCapture(camera))
        for (int loaded = 0; loaded < 2; loaded++)
        {
            if (loaded == 1)
            {
                drone.transform.position = course.package.transform.position-
                    (drone.packageMount.position-drone.transform.position)+Vector3.up*.15f;
                Physics.SyncTransforms();
                if (!drone.PickUpPackage()) throw new InvalidOperationException("Pickup did not start.");
                double deadline = EditorApplication.timeSinceStartup+5;
                while (drone.IsBusy && EditorApplication.timeSinceStartup < deadline) yield return null;
                if (!drone.HasPackage) throw new InvalidOperationException("Package did not attach.");
            }
            for (int pose = 0; pose < poses.Length; pose++)
            {
                // Additional small translations expose motion/transform errors without an autonomous run.
                for (int step = 0; step < (yawStudy ? 8 : pose == 0 ? 3 : 1); step++)
                {
                    drone.transform.position = poses[pose]+Vector3.right*(yawStudy ? 0 : .1f*step);
                    drone.transform.rotation = Quaternion.Euler(0, yawStudy ? 45*step : pose == 2 ? 90 : 0, 0);
                    Physics.SyncTransforms();
                    // Fixture teleport only. The delay models the acquisition budget
                    // of a provisional 30 deg/s turn; it does not certify that turn.
                    if (yawStudy && step > 0)
                    {
                        double readyAt = EditorApplication.timeSinceStartup+1.5;
                        while (EditorApplication.timeSinceStartup < readyAt) yield return null;
                    }
                    DepthEnvelopeAudit.Report();
                    string folder = Path.Combine(output,$"loaded-{loaded}-pose-{pose}-step-{step}");
                    Directory.CreateDirectory(folder);
                    for (int sector = 0; sector < 4; sector++)
                    {
                        var observation = lidar.CaptureSector(sector);
                        if (Vector3.Distance(lidar.Mount.localPosition, expectedMount) > .00001f ||
                            Quaternion.Angle(lidar.Mount.localRotation, Quaternion.identity) > .001f)
                            throw new InvalidOperationException("LiDAR mount changed.");
                        File.WriteAllBytes(Path.Combine(folder,$"lidar-{sector}.bin"),observation.Cloud.data);
                        File.WriteAllText(Path.Combine(folder,$"lidar-{sector}.json"),JsonUtility.ToJson(observation.Metadata));
                        yield return null;
                    }
                    var watch = System.Diagnostics.Stopwatch.StartNew();
                    yield return null; // Mount/setup changes must reach normal GPU processing first.
                    var stamp = DroneCameraMessages.UtcStamp();
                    RgbDepthFrame frame = capture.Capture();
                    var bundle = DroneCameraMessages.Build(frame,camera.SensorCamera,
                        drone.transform.position,drone.transform.rotation,0,stamp);
                    var p = bundle.CameraPose.pose;
                    File.WriteAllBytes(Path.Combine(folder,"camera.depth.f32"),bundle.Depth.data);
                    File.WriteAllBytes(Path.Combine(folder,"camera.rgb8"),bundle.Rgb.data);
                    File.WriteAllText(Path.Combine(folder,"camera.json"),JsonUtility.ToJson(new CameraRecord {
                        seconds=stamp.sec,nanoseconds=stamp.nanosec,
                        position=new Vector3((float)p.position.x,(float)p.position.y,(float)p.position.z),
                        root=DroneRosFrames.ToRosWorld(drone.transform.position),
                        rotation=new Quaternion((float)p.orientation.x,(float)p.orientation.y,(float)p.orientation.z,(float)p.orientation.w),
                        body_rotation=DroneRosFrames.ToRosBodyRotation(drone.transform.rotation),
                        gripper=DroneRosFrames.ToRosWorld(drone.packageMount.position),
                        intrinsics=bundle.Calibration.K,capture_ms=(float)watch.Elapsed.TotalMilliseconds,
                        self_geometry=drone.GetComponent<DroneCameraPublisher>().CaptureSelfGeometry(stamp),
                        unity_yaw_degrees=drone.transform.eulerAngles.y,
                        clearance_cells=yawStudy ? ClassifyClearance(drone.transform, camera.SensorCamera,
                            lidar.Mount.position, loaded == 1) : null }));
                    yield return null;
                }
            }
        }
        Debug.Log("FIXED_SENSOR_COVERAGE_CAPTURE_PASS output="+output);
    }
}
