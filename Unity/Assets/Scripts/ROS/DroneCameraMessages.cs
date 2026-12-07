using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using UnityEngine;

/// <summary>Sensor message formatting; all package perception remains in ROS.</summary>
public static class DroneCameraMessages
{
    public const string WorldFrame = "warehouse";
    public const string BodyFrame = "drone_base";
    public const string OpticalFrame = "package_camera_optical";

    public sealed class Bundle
    {
        public ImageMsg Rgb;
        public ImageMsg Depth;
        public CameraInfoMsg Calibration;
        public PoseStampedMsg DronePose;
        public PoseStampedMsg CameraPose;
        public TFMessageMsg Transforms;
        public StringMsg ViewCapture;
    }

    public static TimeMsg UtcStamp()
    {
        long ticks = DateTime.UtcNow.Ticks - new DateTime(1970, 1, 1).Ticks;
        return new TimeMsg((uint)(ticks / TimeSpan.TicksPerSecond),
            (uint)((ticks % TimeSpan.TicksPerSecond) * 100));
    }

    public static Bundle Build(RgbDepthFrame frame, Camera camera, Vector3 dronePosition,
        Quaternion droneRotation, uint sequence, TimeMsg stamp, string opticalFrame = OpticalFrame)
        => BuildCore(frame, camera, dronePosition, droneRotation, sequence, stamp, opticalFrame, true);

    // Navigation depth has no RGB acquisition. Never fabricate or publish an RGB image.
    public static Bundle BuildDepth(RgbDepthFrame frame, Camera camera, Vector3 dronePosition,
        Quaternion droneRotation, uint sequence, TimeMsg stamp, string opticalFrame = OpticalFrame)
        => BuildCore(frame, camera, dronePosition, droneRotation, sequence, stamp, opticalFrame, false);

    // Select original pixel centres (0, stride, ...), without averaging or filling depth.
    // This is the exact stride-4 grid used by the fixed-source mapper before transport sampling.
    public static Bundle BuildSampledDepth(RgbDepthFrame frame, Camera camera, Vector3 dronePosition,
        Quaternion droneRotation, uint sequence, TimeMsg stamp, int stride)
    {
        if (stride < 1 || frame.Width % stride != 0 || frame.Height % stride != 0)
            throw new ArgumentException("Depth sampling must divide both image dimensions.");
        int width = frame.Width / stride, height = frame.Height / stride;
        var depths = new float[width * height];
        for (int row = 0; row < height; row++)
        for (int column = 0; column < width; column++)
            depths[row * width + column] = frame.DepthMetres[row * stride * frame.Width + column * stride];
        var sampled = new RgbDepthFrame(width, height, null, depths, frame.CaptureTime,
            frame.CameraPosition, frame.CameraRotation);
        var bundle = BuildDepth(sampled, camera, dronePosition, droneRotation, sequence, stamp);
        // BuildDepth centres its lens on the reduced image; selection starts at
        // original pixel zero, so the principal point must instead be divided.
        var original = Calibration(camera, frame.Width, frame.Height, bundle.Calibration.header);
        bundle.Calibration.K = new[] { original.K[0]/stride, 0, original.K[2]/stride,
            0, original.K[4]/stride, original.K[5]/stride, 0, 0, 1.0 };
        bundle.Calibration.P = new[] { original.K[0]/stride, 0, original.K[2]/stride, 0,
            0, original.K[4]/stride, original.K[5]/stride, 0, 0, 0, 1.0, 0 };
        return bundle;
    }

    static Bundle BuildCore(RgbDepthFrame frame, Camera camera, Vector3 dronePosition,
        Quaternion droneRotation, uint sequence, TimeMsg stamp, string opticalFrame, bool includeRgb)
    {
        int pixelCount = checked(frame.Width * frame.Height);
        if (frame.DepthMetres.Length != pixelCount ||
            (includeRgb && (frame.Rgb == null || frame.Rgb.Length != pixelCount * 3)))
            throw new ArgumentException("Frame dimensions do not match its pixel arrays.");

        byte[] depthBytes = new byte[pixelCount * sizeof(float)];
        Buffer.BlockCopy(frame.DepthMetres, 0, depthBytes, 0, depthBytes.Length);
        var opticalHeader = new HeaderMsg(sequence, stamp, opticalFrame);
        Vector3 bodyPosition = ToRosWorld(dronePosition);
        Vector3 cameraPosition = ToRosWorld(frame.CameraPosition);

        // Swapping world Y/Z reflects handedness. Convert basis vectors, not
        // quaternion components. Body axes: forward=-Unity Z, left=Unity X, up=Y.
        Quaternion bodyRotation = ToRosBodyRotation(droneRotation);
        // Optical axes: right=Unity X, down=-Unity Y, forward=Unity Z.
        Quaternion opticalRotation = Quaternion.LookRotation(
            ToRosWorld(frame.CameraRotation * Vector3.forward),
            ToRosWorld(frame.CameraRotation * Vector3.down));
        Quaternion inverseBody = Quaternion.Inverse(bodyRotation);

        return new Bundle
        {
            Rgb = includeRgb ? new ImageMsg(opticalHeader, (uint)frame.Height, (uint)frame.Width,
                "rgb8", 0, (uint)(frame.Width * 3), frame.Rgb) : null,
            Depth = new ImageMsg(opticalHeader, (uint)frame.Height, (uint)frame.Width,
                "32FC1", (byte)(BitConverter.IsLittleEndian ? 0 : 1),
                (uint)(frame.Width * sizeof(float)), depthBytes),
            Calibration = Calibration(camera, frame.Width, frame.Height, opticalHeader),
            DronePose = Pose(bodyPosition, bodyRotation, sequence, stamp),
            CameraPose = Pose(cameraPosition, opticalRotation, sequence, stamp),
            Transforms = new TFMessageMsg(new[]
            {
                Transform(WorldFrame, BodyFrame, bodyPosition, bodyRotation, sequence, stamp),
                Transform(BodyFrame, opticalFrame, inverseBody * (cameraPosition - bodyPosition),
                    inverseBody * opticalRotation, sequence, stamp),
            }),
        };
    }

    public static Vector3 ToRosWorld(Vector3 unityPosition)
    {
        return new Vector3(unityPosition.x, unityPosition.z, unityPosition.y);
    }

    public static Quaternion ToRosBodyRotation(Quaternion unityRotation)
    {
        // ROS body axes: forward=-Unity Z, left=Unity X, up=Unity Y.
        return Quaternion.LookRotation(ToRosWorld(unityRotation * Vector3.up),
            ToRosWorld(unityRotation * Vector3.right));
    }

    private static CameraInfoMsg Calibration(Camera camera, int width, int height, HeaderMsg header)
    {
        double fy = height / (2.0 * Math.Tan(camera.fieldOfView * Math.PI / 360.0));
        double fx = fy * width / (height * camera.aspect);
        // Pixel indices refer to pixel centres, not the image's outer edges.
        double cx = (width - 1) / 2.0;
        double cy = (height - 1) / 2.0;
        return new CameraInfoMsg
        {
            header = header, width = (uint)width, height = (uint)height,
            distortion_model = "plumb_bob", D = new double[5],
            K = new[] { fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0 },
            R = new[] { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 },
            P = new[] { fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0 },
        };
    }

    private static QuaternionMsg Rotation(Quaternion rotation)
    {
        return new QuaternionMsg(rotation.x, rotation.y, rotation.z, rotation.w);
    }

    private static PoseStampedMsg Pose(Vector3 position, Quaternion rotation, uint sequence, TimeMsg stamp)
    {
        return new PoseStampedMsg(new HeaderMsg(sequence, stamp, WorldFrame),
            new PoseMsg(new PointMsg(position.x, position.y, position.z), Rotation(rotation)));
    }

    private static TransformStampedMsg Transform(string parent, string child, Vector3 position,
        Quaternion rotation, uint sequence, TimeMsg stamp)
    {
        return new TransformStampedMsg(new HeaderMsg(sequence, stamp, parent), child,
            new TransformMsg(new Vector3Msg(position.x, position.y, position.z), Rotation(rotation)));
    }
}
