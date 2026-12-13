using System;
using System.IO;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Observe the real ROS mission in Play Mode, without supplying commands or a route.</summary>
[InitializeOnLoad]
public static class CourseDeliveryVerification
{
    const string Running = "CourseDeliveryVerification.Running";
    const string Results = "Library/ros-delivery-verification.jsonl";
    static WarehouseCourse course;
    static double started, nextSample;
    static bool subscribed, sawAttachment;
    static string missionState = "", guidance = "", failure;

    [Serializable]
    class GuidanceStatus { public string phase; }

    [Serializable]
    class Sample
    {
        public double elapsed_seconds;
        public int reset_sequence;
        public string mission_state, guidance, contact, failure;
        public bool package_attached, saw_attachment, delivered, contained, collision_observed, final, passed;
        public Vector3 drone_position_ros, package_position_ros, package_velocity;
    }

    static CourseDeliveryVerification() => EditorApplication.update += Tick;

    // Start ROS with UNITY_MODE=manual before invoking this method in batch mode.
    public static void Begin() => StartTrial(2100);

    public static void BeginBounded() => StartTrial(120);

    public static void BeginProfile() => StartTrial(30);

    static void StartTrial(float maximumSeconds)
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Stop Play before starting a fresh ROS trial.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        TwoWarehouseCourseBuilder.Verify();
        if (UnityEngine.Object.FindAnyObjectByType<HardcodedWarehouseFlight>().enabled)
            throw new InvalidOperationException("The ROS trial requires local flight to be disabled.");
        // Keep the offline physical fixture's network override out of this run.
        SessionState.SetBool("TwoWarehouse.Verification", false);
        course = null;
        subscribed = sawAttachment = false;
        missionState = guidance = "";
        failure = null;
        started = nextSample = 0;
        File.WriteAllText(Results, "");
        SessionState.SetBool(Running, true);
        SessionState.SetFloat(Running+".MaximumSeconds", maximumSeconds);
        EditorApplication.isPlaying = true;
    }

    static void Tick()
    {
        if (!SessionState.GetBool(Running, false) || !EditorApplication.isPlaying) return;
        if (!subscribed)
        {
            course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
            if (course == null) return;
            started = EditorApplication.timeSinceStartup;
            var ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<StringMsg>("/drone/mission_state", message => missionState = message.data);
            ros.Subscribe<StringMsg>("/drone/pickup_trial_status", message => guidance = message.data);
            subscribed = true;
            Application.runInBackground = true;
            QualitySettings.vSyncCount = 0;
            Application.targetFrameRate = 30;
            DepthEnvelopeAudit.Report();
        }
        if (course.drone.HasPackage && !sawAttachment)
        {
            sawAttachment = true;
            DepthEnvelopeAudit.Report();
        }
        bool complete = missionState == "COMPLETE";
        if (course.CollisionObserved) failure = "physical_contact:" + course.ContactName;
        else if (missionState == "FAILED" || (!string.IsNullOrEmpty(guidance) &&
                 JsonUtility.FromJson<GuidanceStatus>(guidance).phase == "FAILED"))
            failure = "mission_failed:" + guidance;
        else if (EditorApplication.timeSinceStartup - started > SessionState.GetFloat(Running+".MaximumSeconds",2100))
            failure = SessionState.GetFloat(Running+".MaximumSeconds",2100) < 2100 ? "bounded_capture_complete" : "trial_timeout";
        bool finished = complete || failure != null;
        bool passed = complete && sawAttachment && !course.drone.HasPackage && course.Delivered &&
                      course.ContainsPackage() && !course.CollisionObserved && failure == null;
        if (complete && !passed) failure = "completion_without_physical_delivery";
        if (finished || EditorApplication.timeSinceStartup >= nextSample)
        {
            Vector3 drone = course.drone.transform.position, package = course.package.transform.position;
            File.AppendAllText(Results, JsonUtility.ToJson(new Sample {
                elapsed_seconds = EditorApplication.timeSinceStartup - started,
                reset_sequence = course.ResetSequence, mission_state = missionState, guidance = guidance,
                contact = course.ContactName, failure = failure, package_attached = course.drone.HasPackage,
                saw_attachment = sawAttachment, delivered = course.Delivered, contained = course.ContainsPackage(),
                collision_observed = course.CollisionObserved, final = finished, passed = passed,
                drone_position_ros = new Vector3(drone.x, drone.z, drone.y),
                package_position_ros = new Vector3(package.x, package.z, package.y),
                package_velocity = course.package.GetComponent<Rigidbody>().linearVelocity
            }) + "\n");
            nextSample = EditorApplication.timeSinceStartup + 1;
        }
        if (!finished) return;
        SessionState.SetBool(Running, false);
        bool boundedCapture = failure == "bounded_capture_complete";
        Debug.Log(boundedCapture ? "ROS_DELIVERY_BOUNDED_CAPTURE_COMPLETE" :
            passed ? "ROS_DELIVERY_VERIFICATION_PASS" : "ROS_DELIVERY_VERIFICATION_FAIL: " + failure);
        EditorApplication.isPlaying = false;
        if (Application.isBatchMode || Environment.GetEnvironmentVariable("COURSE_CHECK_EXIT") == "1")
            EditorApplication.Exit(passed || boundedCapture ? 0 : 1);
    }
}
