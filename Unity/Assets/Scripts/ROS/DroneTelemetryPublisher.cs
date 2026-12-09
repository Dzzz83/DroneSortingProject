using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Physical pose observations; independent of sensing and movement authority.</summary>
[DisallowMultipleComponent]
public sealed class DroneTelemetryPublisher : MonoBehaviour
{
    public static bool LayoutRevisionValidated { get; set; }
    public const string LayoutId = "two_warehouse";
    ROSConnection ros;
    WarehouseCourse course;
    double sessionStarted, nextPublish;
    long sequence;
    string layoutRevision = "";

    [Serializable]
    class LayoutMetadata { public string revision; }

    [Serializable]
    public class Sample
    {
        public int schema_version = 1;
        public string frame_id = "warehouse", unity_session_id, layout_id, layout_revision;
        public int reset_sequence;
        public long sample_sequence;
        public double stamp_utc_s, session_elapsed_s, simulation_time_s;
        public Vector3 position;
        public Quaternion orientation;
    }

    public static double UtcSeconds() => (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;

    void Awake()
    {
        course = GetComponent<WarehouseCourse>();
        sessionStarted = Time.realtimeSinceStartupAsDouble;
        var map = Resources.Load<TextAsset>("CourseMap");
        if (map != null) layoutRevision = JsonUtility.FromJson<LayoutMetadata>(map.text).revision;
    }

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.Telemetry, queue_size: 1);
    }

    public Sample Capture(double elapsedSeconds, double simulationSeconds)
    {
        // Use the same reflected basis conversion as camera-independent body poses.
        Quaternion bodyRotation = DroneCameraMessages.ToRosBodyRotation(transform.rotation);
        return new Sample {
            unity_session_id = course.UnitySessionId, reset_sequence = course.ResetSequence,
            sample_sequence = sequence++, stamp_utc_s = UtcSeconds(),
            session_elapsed_s = elapsedSeconds, simulation_time_s = simulationSeconds,
            layout_id = LayoutId, layout_revision = LayoutRevisionValidated ? layoutRevision : "",
            position = DroneCameraMessages.ToRosWorld(transform.position), orientation = bodyRotation
        };
    }

    void LateUpdate()
    {
        double now = Time.realtimeSinceStartupAsDouble;
        if (course == null || ros == null || now < nextPublish) return;
        // One real sample per frame; no duplicate catch-up burst after a stall.
        nextPublish += .05;
        if (now - nextPublish >= .05) nextPublish = now + .05;
        ros.Publish(DroneRosTopics.Telemetry, new StringMsg(JsonUtility.ToJson(
            Capture(now - sessionStarted, Time.timeAsDouble))));
    }
}
