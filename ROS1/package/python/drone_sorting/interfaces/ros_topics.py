"""ROS topic names shared by the drone sorting nodes."""

STUDY_CAPTURE = "/drone/study/capture"
STUDY_SAMPLES = "/drone/study/samples"
STUDY_SETUP = "/drone/study/setup"
STUDY_STATUS = "/drone/study/status"
STUDY_RGB = "/drone/study/rgb"
STUDY_DETECTIONS = "/drone/study/detections"

CURRENT_POSITION = "/drone/current_position"
FLIGHT_REQUEST = "/drone/flight_request"
FLIGHT_COMMAND = "/drone/flight_command"
FLIGHT_STATE = "/drone/flight_state"
LIDAR_POINTS = "/drone/lidar/points"
LIDAR_CAPTURE = "/drone/lidar/capture"
LIDAR_ENABLED = "/drone/lidar/enabled"
PACKAGE_CLEARANCE_ENABLED = "/drone/camera/clearance_enabled"
CLEARANCE_DEPTH = "/drone/camera/clearance/depth"
CLEARANCE_INFO = "/drone/camera/clearance/info"
CLEARANCE_POSE = "/drone/camera/clearance/pose"
CLEARANCE_DRONE_POSE = "/drone/camera/clearance/drone_pose"
PACKAGE_CLEARANCE_CAPTURE = "/drone/camera/clearance_capture"
TELEMETRY = "/drone/telemetry"
# ROS-only atomic mission/navigation instruction (std_msgs/String JSON).
MOVEMENT_REQUEST = "/drone/movement_request"
TARGET_POSITION = "/drone/target_position"
COMMAND_POSITION = "/drone/command_position"
COMMAND_SPEED = "/drone/command_speed"
PICKUP_TRIAL_STATUS = "/drone/pickup_trial_status"

OBSTACLE_DISTANCES = "/drone/obstacle_distances"
TRAVEL_HEADING = "/drone/travel_heading"

PACKAGE_ACTION = "/drone/package_action"
PACKAGE_ACTION_STATUS = "/drone/package_action_status"

MISSION_STATE = "/drone/mission_state"

PACKAGE_CAMERA_ENABLED = "/drone/camera/enabled"
RGB_IMAGE = "/drone/camera/rgb/image_raw"
DEPTH_IMAGE = "/drone/camera/depth/image_raw"
CAMERA_INFO = "/drone/camera/camera_info"
CAMERA_POSE = "/drone/camera/pose"
CURRENT_POSE = "/drone/current_pose"
TRANSFORMS = "/tf"
PACKAGE_CANDIDATES = "/drone/package_candidates"

FORWARD_RGB_IMAGE = "/drone/forward_camera/rgb/image_raw"
FORWARD_DEPTH_IMAGE = "/drone/forward_camera/depth/image_raw"
FORWARD_CAMERA_INFO = "/drone/forward_camera/camera_info"
FORWARD_CAMERA_POSE = "/drone/forward_camera/pose"
FORWARD_DRONE_POSE = "/drone/forward_camera/drone_pose"
FORWARD_CAMERA_ENABLED = "/drone/avoidance/camera_enabled"
FORWARD_CAMERA_HEADING = "/drone/avoidance/camera_heading"
FORWARD_VIEW_REQUEST = "/drone/avoidance/depth_view_request"
FORWARD_VIEW_CAPTURE = "/drone/forward_camera/view_capture"

FORWARD_RANGE_MAX = "/drone/forward_camera/range_max"

# ROS-only map outputs; Unity does not consume these topics.
LOCAL_MAP_OCCUPIED = "/drone/local_map/occupied"
LOCAL_MAP_FREE = "/drone/local_map/free"
LOCAL_MAP_STATUS = "/drone/local_map/status"

# Proposed routes only; no control topic is published by the planner.
LOCAL_PLAN_GOAL = "/drone/local_planner/goal"
LOCAL_PLAN_PATH = "/drone/local_planner/path"
LOCAL_PLAN_STATUS = "/drone/local_planner/status"
LOCAL_PLAN_SCAN_HEADING = "/drone/local_planner/scan_heading"
COURSE_OBSERVATIONS = "/drone/course/observations"

COURSE_RESET = "/drone/course/reset"
# ROS-only navigation coordinator status; Unity does not consume it.
NAVIGATION_STATUS = "/drone/navigation/status"

# Ordered, expiring depth-travel and precise-positioning segments (std_msgs/String JSON).
APPROVED_TRAJECTORY = "/drone/approved_trajectory"

TRAJECTORY_STATUS = "/drone/trajectory_status"
