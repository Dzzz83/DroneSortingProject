using System;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.Sensor;
using RosMessageTypes.Tf2;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Publishes synchronized sensor observations, without perception or navigation.</summary>
[DisallowMultipleComponent]
public class DroneCameraPublisher : MonoBehaviour
{
    [Serializable]
    public sealed class SelfGeometry
    {
        public string session;
        public int reset_sequence;
        public uint seconds, nanoseconds;
        public Vector3[] self_min, self_max;
        public float capture_ms;
        public int pixel_stride = 4;
    }

    // Known vehicle geometry classifies self returns; it never measures external obstacles.
    public SelfGeometry CaptureSelfGeometry(RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
    {
        var renderers = new System.Collections.Generic.List<Renderer>(GetComponentsInChildren<Renderer>());
        var handling = GetComponent<DroneDelivery.PackageHandling>();
        // A physical gripper uses a joint rather than parenting. The held load
        // is still part of our known assembly and must keep its own shadows.
        if (handling != null && handling.HasPackage && !handling.HeldPackage.transform.IsChildOf(transform))
            renderers.AddRange(handling.HeldPackage.GetComponentsInChildren<Renderer>());
        var minimum = new System.Collections.Generic.List<Vector3>();
        var maximum = new System.Collections.Generic.List<Vector3>();
        foreach (var renderer in renderers)
        {
            if (!renderer.enabled || !renderer.gameObject.activeInHierarchy) continue;
            minimum.Add(DroneRosFrames.ToRosWorld(renderer.bounds.min));
            maximum.Add(DroneRosFrames.ToRosWorld(renderer.bounds.max));
        }
        var course = GetComponent<WarehouseCourse>();
        return new SelfGeometry {
            session=course.UnitySessionId, reset_sequence=course.ResetSequence,
            seconds=stamp.sec,nanoseconds=stamp.nanosec,self_min=minimum.ToArray(),self_max=maximum.ToArray() };
    }
    [SerializeField, Range(0.1f, 10f)] private float framesPerSecond = 2f;
    [SerializeField, Min(0.001f)] private float minimumDepth = 0.2f;
    [SerializeField, Min(0.002f)] private float maximumDepth = 15f;

    readonly RenderedCaptureScheduler captureScheduler = new RenderedCaptureScheduler();
    private ROSConnection ros;
    private DroneRgbCamera sensor;
    private RgbDepthCapture capture;
    private double nextPackageTime, nextClearanceTime;
    private uint clearanceSequence;
    private uint sequence;
    private bool requested = true;
    private bool clearanceRequested;

    private void Start()
    {
        sensor = DroneRgbCamera.EnsureOnDrone(gameObject);
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ImageMsg>(DroneRosTopics.RgbImage, queue_size: 1);
        ros.RegisterPublisher<ImageMsg>(DroneRosTopics.DepthImage, queue_size: 1);
        ros.RegisterPublisher<CameraInfoMsg>(DroneRosTopics.CameraInfo, queue_size: 1);
        ros.RegisterPublisher<PoseStampedMsg>(DroneRosTopics.CameraPose, queue_size: 1);
        ros.RegisterPublisher<PoseStampedMsg>(DroneRosTopics.CurrentPose, queue_size: 1);
        ros.RegisterPublisher<TFMessageMsg>(DroneRosTopics.Transforms, queue_size: 1);
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.PackageClearanceCapture, queue_size: 1);
        ros.RegisterPublisher<ImageMsg>(DroneRosTopics.ClearanceDepth, queue_size: 1);
        ros.RegisterPublisher<CameraInfoMsg>(DroneRosTopics.ClearanceInfo, queue_size: 1);
        ros.RegisterPublisher<PoseStampedMsg>(DroneRosTopics.ClearancePose, queue_size: 1);
        ros.RegisterPublisher<PoseStampedMsg>(DroneRosTopics.ClearanceDronePose, queue_size: 1);
        ros.Subscribe<BoolMsg>(DroneRosTopics.PackageCameraEnabled, message => requested = message.data);
        ros.Subscribe<BoolMsg>(DroneRosTopics.PackageClearanceEnabled, message => clearanceRequested = message.data);
    }

    private void LateUpdate()
    {
        if (captureScheduler.IsPending || ros == null || !ros.HasConnectionThread || ros.HasConnectionError) return;
        double now = Time.unscaledTimeAsDouble;
        bool packageDue = requested && now >= nextPackageTime;
        bool clearanceDue = clearanceRequested && now >= nextClearanceTime;
        if (!packageDue && !clearanceDue) return;

        var course = GetComponent<WarehouseCourse>();
        int reset = course.ResetSequence;
        // Resources/mounts are prepared in LateUpdate, before normal GPU scene processing.
        try
        {
            if (capture == null) capture = new RgbDepthCapture(sensor, minimumDepth, maximumDepth);
            captureScheduler.Queue(PublishCapture,
                () => isActiveAndEnabled && course.ResetSequence == reset &&
                    ros.HasConnectionThread && !ros.HasConnectionError,
                CaptureFailed);
        }
        catch (Exception error) { CaptureFailed(error); }
    }

    void PublishCapture()
    {
        // Recompute both consumers at acquisition: another deadline may have
        // elapsed while waiting, and should share this render/readback.
        double now = Time.unscaledTimeAsDouble;
        bool packageDue = requested && now >= nextPackageTime;
        bool clearanceDue = clearanceRequested && now >= nextClearanceTime;
        if (!packageDue && !clearanceDue) return;
        if (packageDue) nextPackageTime = now + 1.0 / framesPerSecond;
        if (clearanceDue) nextClearanceTime = now + .2;
        try
        {
            var watch = System.Diagnostics.Stopwatch.StartNew();
            var stamp = DroneCameraMessages.UtcStamp();
            Vector3 dronePosition = transform.position;
            Quaternion droneRotation = transform.rotation;
            RgbDepthFrame frame = capture.Capture(includeRgb: packageDue);
            float captureMs = (float)watch.Elapsed.TotalMilliseconds;
            if (packageDue)
            {
                var messages = DroneCameraMessages.Build(frame, sensor.SensorCamera,
                    dronePosition, droneRotation, sequence++, stamp);
                ros.Publish(DroneRosTopics.Transforms, messages.Transforms);
                ros.Publish(DroneRosTopics.CurrentPose, messages.DronePose);
                ros.Publish(DroneRosTopics.CameraPose, messages.CameraPose);
                ros.Publish(DroneRosTopics.CameraInfo, messages.Calibration);
                ros.Publish(DroneRosTopics.RgbImage, messages.Rgb);
                ros.Publish(DroneRosTopics.DepthImage, messages.Depth);
            }
            if (clearanceDue)
            {
                var messages = DroneCameraMessages.BuildSampledDepth(frame, sensor.SensorCamera,
                    dronePosition, droneRotation, clearanceSequence++, stamp, 4);
                var geometry = CaptureSelfGeometry(stamp);
                geometry.capture_ms = captureMs;
                ros.Publish(DroneRosTopics.ClearanceDronePose, messages.DronePose);
                ros.Publish(DroneRosTopics.ClearancePose, messages.CameraPose);
                ros.Publish(DroneRosTopics.ClearanceInfo, messages.Calibration);
                ros.Publish(DroneRosTopics.ClearanceDepth, messages.Depth);
                ros.Publish(DroneRosTopics.PackageClearanceCapture,
                    new StringMsg(JsonUtility.ToJson(geometry)));
            }
        }
        catch (Exception exception) { CaptureFailed(exception); }
    }

    void CaptureFailed(Exception exception)
    {
        Debug.LogException(exception, this);
        enabled = false;
    }

    private void OnDisable()
    {
        captureScheduler.Cancel();
        capture?.Dispose();
        capture = null;
    }

    private void OnValidate()
    {
        framesPerSecond = Mathf.Clamp(framesPerSecond, 0.1f, 10f);
        minimumDepth = Mathf.Max(0.001f, minimumDepth);
        maximumDepth = Mathf.Max(minimumDepth + 0.001f, maximumDepth);
    }
}
