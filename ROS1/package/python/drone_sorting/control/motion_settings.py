"""Read and validate the shared controller's ROS settings in one place."""

from dataclasses import dataclass

import rospy

from drone_sorting.interfaces.parameters import read_bool, read_float


def load_flight_profile() -> str:
    profile = rospy.get_param("~flight_profile", "legacy")
    if not isinstance(profile, str) or profile not in ("legacy", "physics_bench", "warehouse_hold"):
        raise ValueError("flight_profile must be legacy, physics_bench or warehouse_hold")
    return profile


@dataclass(frozen=True)
class MotionSettings:
    maximum_speed: float
    update_rate: float
    maximum_command_lead: float
    position_timeout: float
    target_timeout: float
    speed_timeout: float
    enable_dynamic_speed: bool
    avoidance_mode: str
    use_approved_trajectories: bool
    use_movement_requests: bool
    require_course_feedback: bool
    obstacle_timeout: float


def load_motion_settings() -> MotionSettings:
    maximum_speed = read_float("speed", 2.0, positive=True)
    update_rate = read_float("update_rate", 20.0)
    if not 1 <= update_rate <= 100:
        raise ValueError("update_rate must be between 1 and 100 Hz")
    maximum_command_lead = read_float("maximum_command_lead", 0.25, positive=True)
    position_timeout = read_float("position_timeout", 0.0)
    target_timeout = read_float("target_timeout", 0.0)
    speed_timeout = read_float("speed_timeout", 0.0)
    obstacle_timeout = read_float("obstacle_timeout", 0.0)
    if min(position_timeout, target_timeout, speed_timeout, obstacle_timeout) < 0:
        raise ValueError("Motion feedback timeouts must be nonnegative")

    enable_dynamic_speed = read_bool("enable_dynamic_speed", False)
    enable_obstacle_avoidance = read_bool("enable_obstacle_avoidance", True)
    avoidance_mode = rospy.get_param("~avoidance_mode", None)
    if avoidance_mode is None:
        avoidance_mode = "heuristic" if enable_obstacle_avoidance else "none"
    if not isinstance(avoidance_mode, str) or avoidance_mode not in ("none", "heuristic", "depth"):
        raise ValueError("avoidance_mode must be none, heuristic or depth")
    if avoidance_mode == "depth" and (
        position_timeout <= 0 or target_timeout <= 0
        or (enable_dynamic_speed and speed_timeout <= 0)
    ):
        raise ValueError("Depth mode requires nonzero position, target and active speed timeouts")

    # Read even when depth is disabled so malformed settings cannot hide behind a mode switch.
    smooth_trajectory_enabled = read_bool("depth_smooth_trajectory_enabled", False)
    use_approved_trajectories = avoidance_mode == "depth" and smooth_trajectory_enabled
    depth_after_pickup = read_bool("depth_after_pickup", False)
    if depth_after_pickup and not (use_approved_trajectories and enable_dynamic_speed):
        raise ValueError("depth_after_pickup requires smooth depth trajectories and dynamic speed")

    use_movement_requests = read_bool("use_movement_requests", False) or depth_after_pickup
    require_course_feedback = read_bool("require_course_feedback", False)
    if require_course_feedback and not use_movement_requests:
        raise ValueError("require_course_feedback requires movement requests")

    return MotionSettings(
        maximum_speed=maximum_speed, update_rate=update_rate,
        maximum_command_lead=maximum_command_lead,
        position_timeout=position_timeout, target_timeout=target_timeout, speed_timeout=speed_timeout,
        enable_dynamic_speed=enable_dynamic_speed, avoidance_mode=avoidance_mode,
        use_approved_trajectories=use_approved_trajectories, use_movement_requests=use_movement_requests,
        require_course_feedback=require_course_feedback, obstacle_timeout=obstacle_timeout,
    )
