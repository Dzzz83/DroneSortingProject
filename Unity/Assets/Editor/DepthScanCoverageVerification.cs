using System;
using System.Collections;
using System.IO;
using DroneDelivery;
using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Offline physical sensing fixture; never supplies autonomous navigation.</summary>
[InitializeOnLoad]
public static class DepthScanCoverageVerification
{
    const string Running = "DepthScanCoverageVerification.Running";
    static IEnumerator routine;

    [Serializable]
    sealed class CaptureRecord
    {
        public string mode;
        public int pose_index, view_index;
        public uint seconds, nanoseconds;
        public Vector3 camera_position_ros, root_position_ros;
        public Quaternion optical_rotation_ros;
        public double[] intrinsics;
        public bool package_attached;
    }

    static DepthScanCoverageVerification() => EditorApplication.update += Tick;

    public static void Begin()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Stop Play first.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        TwoWarehouseCourseBuilder.Verify();
        SessionState.SetBool("TwoWarehouse.Verification", false);
        SessionState.SetBool(Running, true);
        EditorApplication.isPlaying = true;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void DisableFixtureNetwork()
    {
        if (SessionState.GetBool(Running, false)) ROSConnection.GetOrCreateInstance().ConnectOnStart = false;
    }

    static void Tick()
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

    static void Finish(int result)
    {
        routine = null;
        SessionState.SetBool(Running, false);
        EditorApplication.isPlaying = false;
        if (Application.isBatchMode) EditorApplication.Exit(result);
    }

    static IEnumerator Capture()
    {
        double ready = EditorApplication.timeSinceStartup+1;
        while (EditorApplication.timeSinceStartup < ready) yield return null;
        Application.runInBackground = true;
        QualitySettings.vSyncCount = 0;
        Application.targetFrameRate = 30;
        string output = Environment.GetEnvironmentVariable("DEPTH_COVERAGE_OUTPUT");
        if (string.IsNullOrEmpty(output) || Directory.Exists(output))
            throw new InvalidOperationException("DEPTH_COVERAGE_OUTPUT must name a new evidence directory.");
        Directory.CreateDirectory(output);
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var drone = course.drone;
        var sensor = drone.GetComponent<ForwardObstacleCamera>();
        sensor.enabled = false; // Only the explicit fixture captures below.
        drone.GetComponent<DroneCameraPublisher>().enabled = false;
        drone.transform.position = course.package.transform.position-
            (drone.packageMount.position-drone.transform.position)+Vector3.up*.15f;
        Physics.SyncTransforms();
        if (!drone.PickUpPackage()) throw new InvalidOperationException("Physical pickup did not start.");
        double deadline = EditorApplication.timeSinceStartup+5;
        while (drone.IsBusy && EditorApplication.timeSinceStartup < deadline) yield return null;
        if (!drone.HasPackage) throw new InvalidOperationException("Physical package did not attach.");
        // ROS (x,y,z) positions from the recorded slow sections, expressed in Unity (x,z,y).
        Vector3[] poses = { new Vector3(34,3,55), new Vector3(34.125f,2.875f,56.555f),
                            new Vector3(35.125f,2.875f,66.395f), new Vector3(34,3,115) };
        Vector3[] directions = { Vector3.forward,Vector3.right,Vector3.back,Vector3.left,Vector3.up,Vector3.down };
        int frameNumber = 0;
        long sessionStarted = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        for (int poseIndex=0; poseIndex<poses.Length; poseIndex++)
        {
            drone.transform.position = poses[poseIndex];
            Physics.SyncTransforms();
            foreach (string mode in new[] { "legacy", "coordinated" })
            {
                sensor.ApplyViewRequest("");
                for (int view=0; view<48; view++)
                {
                    if (mode == "coordinated")
                    {
                        if (!sensor.ApplyViewRequest(JsonUtility.ToJson(new ForwardObstacleCamera.DepthViewRequest {
                            session = new string('b',32), session_started_ms = sessionStarted,
                            reset_sequence = course.ResetSequence, request_number = view, view_index = view%24 })))
                            throw new InvalidOperationException("Fixture view request rejected.");
                    }
                    else
                    {
                        Vector3 direction = directions[view%6];
                        sensor.SendMessage("ReceiveHeading", new Vector3Msg(direction.x,direction.z,direction.y));
                    }
                    var bundle = sensor.CaptureObservation();
                    var camera = bundle.CameraPose.pose;
                    var root = bundle.DronePose.pose.position;
                    string prefix = Path.Combine(output,"frame-"+(frameNumber++).ToString("D4"));
                    File.WriteAllBytes(prefix+".depth.f32",bundle.Depth.data);
                    File.WriteAllText(prefix+".json",JsonUtility.ToJson(new CaptureRecord {
                        mode=mode, pose_index=poseIndex, view_index=view%24,
                        seconds=bundle.Depth.header.stamp.sec, nanoseconds=bundle.Depth.header.stamp.nanosec,
                        camera_position_ros=new Vector3((float)camera.position.x,(float)camera.position.y,(float)camera.position.z),
                        root_position_ros=new Vector3((float)root.x,(float)root.y,(float)root.z),
                        optical_rotation_ros=new Quaternion((float)camera.orientation.x,(float)camera.orientation.y,
                            (float)camera.orientation.z,(float)camera.orientation.w),
                        intrinsics=bundle.Calibration.K, package_attached=drone.HasPackage }));
                    // Reproduce one discarded repeat during processing. It must
                    // change neither the coordinated mount nor its ray grid.
                    sensor.CaptureObservation();
                    yield return null;
                }
            }
        }
        if (!drone.HasPackage) throw new InvalidOperationException("Fixture lost the package.");
        Debug.Log("DEPTH_SCAN_COVERAGE_CAPTURE_PASS frames="+frameNumber+" output="+output);
    }
}
