"""ROS topic names shared by the drone sorting nodes."""


OCCUPANCY = "/drone/occupancy"
CURRENT_POSITION = "/drone/current_position"
TELEMETRY = "/drone/telemetry"
# ROS-only atomic mission/navigation instruction (std_msgs/String JSON).
MOVEMENT_REQUEST = "/drone/movement_request"
PICKUP_TRIAL_STATUS = "/drone/pickup_trial_status"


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




COURSE_OBSERVATIONS = "/drone/course/observations"

COURSE_RESET = "/drone/course/reset"
# ROS-only navigation coordinator status; Unity does not consume it.
NAVIGATION_DIAGNOSTICS = "/drone/navigation/diagnostics"
NAVIGATION_STATUS = "/drone/navigation/status"
# Display-only PPO steering distribution fan state (std_msgs/String JSON).
PPO_VISUAL = "/drone/ppo/visual"

# Ordered, expiring occupancy-approved movement segments (std_msgs/String JSON).
APPROVED_TRAJECTORY = "/drone/approved_trajectory"

TRAJECTORY_STATUS = "/drone/trajectory_status"
