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
    [SerializeField, Range(0.1f, 10f)] private float framesPerSecond = 2f;
    [SerializeField, Min(0.001f)] private float minimumDepth = 0.2f;
    [SerializeField, Min(0.002f)] private float maximumDepth = 15f;

    readonly RenderedCaptureScheduler captureScheduler = new RenderedCaptureScheduler();
    private ROSConnection ros;
    private DroneRgbCamera sensor;
    private RgbDepthCapture capture;
    private double nextPackageTime;
    private uint sequence;
    private bool requested;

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
        ros.Subscribe<BoolMsg>(DroneRosTopics.PackageCameraEnabled, message => requested = message.data);
    }

    private void LateUpdate()
    {
        if (captureScheduler.IsPending || ros == null || !ros.HasConnectionThread || ros.HasConnectionError) return;
        double now = Time.unscaledTimeAsDouble;
        bool packageDue = requested && now >= nextPackageTime;
        if (!packageDue) return;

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
        // Acquire after normal rendering, with one shared acquisition timestamp.
        double now = Time.unscaledTimeAsDouble;
        bool packageDue = requested && now >= nextPackageTime;
        if (!packageDue) return;
        if (packageDue) nextPackageTime = now + 1.0 / framesPerSecond;
        try
        {
            var stamp = DroneCameraMessages.UtcStamp();
            Vector3 dronePosition = transform.position;
            Quaternion droneRotation = transform.rotation;
            RgbDepthFrame frame = capture.Capture(includeRgb: packageDue);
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
