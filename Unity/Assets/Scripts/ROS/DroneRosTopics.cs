public static class DroneRosTopics
{
    public const string Telemetry = "/drone/telemetry";
    public const string CurrentPosition = "/drone/current_position";
    public const string ApprovedTrajectory = "/drone/approved_trajectory";
    public const string TrajectoryStatus = "/drone/trajectory_status";
    public const string PackageAction = "/drone/package_action";
    public const string PackageActionStatus = "/drone/package_action_status";
    public const string PackageCameraEnabled = "/drone/camera/enabled";
    public const string RgbImage = "/drone/camera/rgb/image_raw";
    public const string DepthImage = "/drone/camera/depth/image_raw";
    public const string CameraInfo = "/drone/camera/camera_info";
    public const string CameraPose = "/drone/camera/pose";
    public const string CurrentPose = "/drone/current_pose";
    public const string Transforms = "/tf";
    public const string PpoVisual = "/drone/ppo/visual";
}
