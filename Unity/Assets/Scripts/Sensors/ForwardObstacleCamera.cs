using System;
using System.Collections.Generic;
using DroneDelivery;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Opt-in RGB-depth sensor with a ROS-controlled viewing direction.</summary>
[DisallowMultipleComponent]
public sealed class ForwardObstacleCamera : MonoBehaviour
{
    public const string OpticalFrame = "forward_camera_optical";
    public const string MountName = "ForwardObstacleCamera";
    public const float MinimumDepth = .2f;
    public const float MaximumDepth = 15f;
    [SerializeField, Range(1f, 10f)] float framesPerSecond = 6f;
    // The forward stream is opt-in and primarily consumed by the depth mapper.
    // Turn this off to restore the original rendered RGB+depth capture.
    [SerializeField] bool physicsDepthOnly = true;
    readonly RenderedCaptureScheduler captureScheduler = new RenderedCaptureScheduler();
    bool renderedViewPrepared;
    DepthViewRequest preparedRequest;
    Vector3 preparedHeading;
    int preparedReset;
    DroneRgbCamera sensor;
    RgbDepthCapture capture;
    ROSConnection ros;
    bool requested;
    Vector3 heading = Vector3.forward;
    double nextCapture;
    uint sequence;
    DepthViewRequest viewRequest;
    WarehouseCourse course;
    static readonly Vector3[] ScanDirections = {
        Vector3.forward, Vector3.right, Vector3.back, Vector3.left, Vector3.up, Vector3.down };

    [Serializable]
    public sealed class DepthViewRequest
    {
        public string session;
        public long session_started_ms;
        public int reset_sequence, request_number, view_index;
    }

    [Serializable]
    sealed class DepthViewCapture
    {
        public DepthViewRequest request;
        public uint capture_sequence, seconds, nanoseconds;
    }
    readonly Dictionary<MeshRenderer, MaterialPropertyBlock> originalBodyProperties =
        new Dictionary<MeshRenderer, MaterialPropertyBlock>();

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ImageMsg>(DroneRosTopics.ForwardRgbImage, queue_size: 1);
        ros.RegisterPublisher<ImageMsg>(DroneRosTopics.ForwardDepthImage, queue_size: 1);
        ros.RegisterPublisher<Float32Msg>(DroneRosTopics.ForwardRangeMax, queue_size: 1);
        ros.RegisterPublisher<CameraInfoMsg>(DroneRosTopics.ForwardCameraInfo, queue_size: 1);
        ros.RegisterPublisher<PoseStampedMsg>(DroneRosTopics.ForwardCameraPose, queue_size: 1);
        ros.RegisterPublisher<PoseStampedMsg>(DroneRosTopics.ForwardDronePose, queue_size: 1);
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.ForwardViewCapture, queue_size: 1);
        ros.Subscribe<BoolMsg>(DroneRosTopics.ForwardCameraEnabled, message => {
            requested = message.data;
            if (!requested)
            {
                captureScheduler.Cancel();
                renderedViewPrepared = false;
                viewRequest = null;
            }
        });
        ros.Subscribe<StringMsg>(DroneRosTopics.ForwardViewRequest, message => ApplyViewRequest(message.data));
        ros.Subscribe<Vector3Msg>(DroneRosTopics.ForwardCameraHeading, ReceiveHeading);
    }

    public bool ApplyViewRequest(string json)
    {
        if (string.IsNullOrEmpty(json))
        {
            captureScheduler.Cancel();
            renderedViewPrepared = false;
            viewRequest = null;
            return true;
        }
        DepthViewRequest incoming;
        try { incoming = JsonUtility.FromJson<DepthViewRequest>(json); }
        catch (Exception) { return false; }
        if (course == null) course = GetComponent<WarehouseCourse>();
        if (incoming == null || incoming.session == null || incoming.session.Length != 32 ||
            incoming.session_started_ms <= 0 || incoming.reset_sequence < 0 ||
            incoming.request_number < 0 || incoming.view_index < 0 || incoming.view_index >= 24 ||
            (course != null && incoming.reset_sequence != course.ResetSequence)) return false;
        foreach (char c in incoming.session)
            if (!(c >= '0' && c <= '9') && !(c >= 'a' && c <= 'f')) return false;
        if (viewRequest != null)
        {
            if (incoming.session == viewRequest.session)
            {
                if (incoming.session_started_ms != viewRequest.session_started_ms ||
                    incoming.reset_sequence != viewRequest.reset_sequence ||
                    incoming.request_number < viewRequest.request_number) return false;
                if (incoming.request_number == viewRequest.request_number)
                    return incoming.view_index == viewRequest.view_index;
            }
            else if (incoming.session_started_ms <= viewRequest.session_started_ms) return false;
        }
        captureScheduler.Cancel();
        renderedViewPrepared = false;
        viewRequest = incoming;
        heading = ScanDirections[incoming.view_index % 6];
        nextCapture = 0;
        return true;
    }

    void ReceiveHeading(Vector3Msg message)
    {
        if (viewRequest != null) return; // The explicit scan request owns this view.
        var direction = new Vector3((float)message.x, (float)message.z, (float)message.y);
        if (float.IsFinite(direction.x) && float.IsFinite(direction.y) &&
            float.IsFinite(direction.z) && direction.sqrMagnitude > .000001f)
        {
            direction.Normalize();
            if ((direction - heading).sqrMagnitude > .000001f)
                nextCapture = 0; // A new view need not wait for the old view's cadence.
            if (direction != heading)
            {
                captureScheduler.Cancel();
                renderedViewPrepared = false;
            }
            heading = direction;
        }
    }

    void LateUpdate()
    {
        if (captureScheduler.IsPending || !requested || ros == null || !ros.HasConnectionThread || ros.HasConnectionError ||
            Time.unscaledTimeAsDouble < nextCapture) return;
        if (viewRequest != null && course != null && viewRequest.reset_sequence != course.ResetSequence) return;
        if (physicsDepthOnly) { PublishObservation(); return; }
        try
        {
            PrepareRenderedObservation();
            var request = viewRequest;
            var direction = heading;
            if (course == null) course = GetComponent<WarehouseCourse>();
            int reset = course == null ? 0 : course.ResetSequence;
            captureScheduler.Queue(PublishObservation,
                () => isActiveAndEnabled && requested && ReferenceEquals(request, viewRequest) &&
                    direction == heading && (course == null || course.ResetSequence == reset) &&
                    ros.HasConnectionThread && !ros.HasConnectionError,
                CaptureFailed);
        }
        catch (Exception error) { CaptureFailed(error); }
    }

    void PublishObservation()
    {
        nextCapture = Time.unscaledTimeAsDouble + 1.0 / framesPerSecond;
        try
        {
            var bundle = CaptureObservation();
            ros.Publish(DroneRosTopics.ForwardRangeMax, new Float32Msg(MaximumDepth));
            ros.Publish(DroneRosTopics.ForwardCameraPose, bundle.CameraPose);
            ros.Publish(DroneRosTopics.ForwardDronePose, bundle.DronePose);
            ros.Publish(DroneRosTopics.ForwardCameraInfo, bundle.Calibration);
            if (bundle.Rgb != null) ros.Publish(DroneRosTopics.ForwardRgbImage, bundle.Rgb);
            ros.Publish(DroneRosTopics.ForwardDepthImage, bundle.Depth);
            if (bundle.ViewCapture != null) ros.Publish(DroneRosTopics.ForwardViewCapture, bundle.ViewCapture);
        }
        catch (Exception exception) { CaptureFailed(exception); }
    }

    void CaptureFailed(Exception exception)
    {
        Debug.LogException(exception, this);
        requested = false;
        captureScheduler.Cancel();
        capture?.Dispose();
        capture = null;
        renderedViewPrepared = false;
    }

    /// <summary>Prepare an optional rendered view before normal GPU scene processing.</summary>
    public void PrepareRenderedObservation()
    {
        PrepareView();
        if (capture == null)
            capture = new RgbDepthCapture(sensor, MinimumDepth, MaximumDepth, reportClearRange: true);
        foreach (var renderer in GetComponentsInChildren<Renderer>())
            if (renderer.GetComponentInParent<DeliveryPackage>() == null)
                EnsureImmediateBodyMask(renderer);
        if (course == null) course = GetComponent<WarehouseCourse>();
        preparedReset = course == null ? 0 : course.ResetSequence;
        preparedRequest = viewRequest;
        preparedHeading = heading;
        renderedViewPrepared = true;
    }

    void PrepareView()
    {
        if (sensor == null)
        {
            var mount = new GameObject(MountName);
            mount.transform.SetParent(transform, false);
            sensor = mount.AddComponent<DroneRgbCamera>();
            sensor.ConfigureLens(320, 240, 90f);
        }
        // Pan below the body, near the carried envelope's vertical centre.
        // This does not change the drone transform or spectator camera.
        // Looking straight up/down needs a non-parallel reference-up vector.
        var referenceUp = Mathf.Abs(Vector3.Dot(heading, Vector3.up)) > .99f
            ? Vector3.forward : Vector3.up;
        // Alternate centre and corner views over successive six-view scans.
        // The corner lies behind and beside the viewing direction, giving dense
        // 90-degree coverage beneath/around the load while preserving occlusion.
        // Coordinated scans retain the requested variant across disposable extra
        // captures. Heading-only callers retain the original autonomous cycling.
        uint viewIndex = viewRequest == null ? sequence % 24 : (uint)viewRequest.view_index;
        bool isCornerView = (viewIndex / 6) % 2 != 0;
        Vector3 offset = Vector3.zero;
        if (isCornerView)
            offset = Mathf.Abs(heading.y) > .99f ? Vector3.right * 1.25f :
                (new Vector3(-heading.z, 0, heading.x) - heading) * 1.25f;
        sensor.transform.SetPositionAndRotation(transform.position + Vector3.down * .5f + offset,
            Quaternion.LookRotation(heading, referenceUp));
    }

    /// <summary>Physics capture is synchronous; rendered capture requires prior preparation and scheduling.</summary>
    public DroneCameraMessages.Bundle CaptureObservation()
    {
        if (physicsDepthOnly) PrepareView();
        else if (!renderedViewPrepared || !RenderedCaptureScheduler.IsAcquiring ||
            !ReferenceEquals(preparedRequest,viewRequest) || preparedHeading != heading ||
            (course != null && course.ResetSequence != preparedReset))
            throw new InvalidOperationException("Prepare the rendered view before queuing its acquisition.");
        renderedViewPrepared = false;
        var stamp = DroneCameraMessages.UtcStamp();
        Vector3 bodyPosition = transform.position;
        Quaternion bodyRotation = transform.rotation;
        RgbDepthFrame frame;
        if (physicsDepthOnly)
        {
            // No GPU render, depth shader, texture readback, or invented RGB.
            int width = sensor.ImageWidth, height = sensor.ImageHeight;
            frame = new RgbDepthFrame(width, height, Array.Empty<byte>(),
                new float[width * height], Time.timeAsDouble,
                sensor.SensorCamera.transform.position, sensor.SensorCamera.transform.rotation);
        }
        else
        {
            if (capture == null)
                capture = new RgbDepthCapture(sensor, MinimumDepth, MaximumDepth, reportClearRange: true);
            frame = CaptureWithoutOwnBody();
        }
        uint viewIndex = viewRequest == null ? sequence % 24 : (uint)viewRequest.view_index;
        // Timestamp the actual physics acquisition, rather than retimestamping cached data.
        // Includes invisible solid collision proxies. Unsampled pixels remain NaN.
        // Shift the sparse grid between full centre/side sweeps. These are new
        // physical rays, not interpolation into pixels that were never measured.
        int pixelOffset = (viewIndex / 12) % 2 == 0 ? 0 : PhysicsObstacleDepth.PixelStride / 2;
        PhysicsObstacleDepth.Measure(frame, sensor.SensorCamera, transform, pixelOffset);
        uint captureSequence = sequence++;
        var bundle = physicsDepthOnly
            ? DroneCameraMessages.BuildDepth(frame, sensor.SensorCamera,
                bodyPosition, bodyRotation, captureSequence, stamp, OpticalFrame)
            : DroneCameraMessages.Build(frame, sensor.SensorCamera,
                bodyPosition, bodyRotation, captureSequence, stamp, OpticalFrame);
        if (viewRequest != null)
            bundle.ViewCapture = new StringMsg(JsonUtility.ToJson(new DepthViewCapture {
                request = viewRequest, capture_sequence = captureSequence,
                seconds = stamp.sec, nanoseconds = stamp.nanosec }));
        return bundle;
    }

    RgbDepthFrame CaptureWithoutOwnBody()
    {
        var ownRenderers = GetComponentsInChildren<Renderer>();
        var original = new bool[ownRenderers.Length];
        try
        {
            for (int i = 0; i < ownRenderers.Length; i++)
            {
                original[i] = ownRenderers[i].forceRenderingOff;
                // An attached package is parented below the drone, but remains a
                // real sensor occluder. Hide only the drone's own geometry.
                if (ownRenderers[i].GetComponentInParent<DeliveryPackage>() == null)
                {
                    ownRenderers[i].forceRenderingOff = true;
                }
            }
            return capture.Capture();
        }
        finally
        {
            // On-demand capture/readback finishes before returning. Other cameras
            // see the original renderer flags, even when the sensor capture fails.
            for (int i = 0; i < ownRenderers.Length; i++)
                if (ownRenderers[i] != null) ownRenderers[i].forceRenderingOff = original[i];
        }
    }

    void EnsureImmediateBodyMask(Renderer renderer)
    {
        if (!(renderer is MeshRenderer mesh) || originalBodyProperties.ContainsKey(mesh)) return;
        var original = new MaterialPropertyBlock();
        mesh.GetPropertyBlock(original);
        originalBodyProperties.Add(mesh, original);
        // HDRP's GPU Resident Drawer can retain body visibility across these
        // on-demand captures after movement/panning. A custom property block
        // uses the documented per-renderer CPU path, where the mask is immediate.
        // The marker is unused by materials; existing visual properties survive.
        var properties = new MaterialPropertyBlock();
        mesh.GetPropertyBlock(properties);
        properties.SetFloat("_SensorCaptureCpuRendering", 1f);
        mesh.SetPropertyBlock(properties);
    }

    void OnDisable()
    {
        captureScheduler.Cancel();
        renderedViewPrepared = false;
        capture?.Dispose(); capture = null;
        foreach (var entry in originalBodyProperties)
            if (entry.Key != null) entry.Key.SetPropertyBlock(entry.Value);
        originalBodyProperties.Clear();
    }
}
