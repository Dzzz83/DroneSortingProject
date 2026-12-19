"""Immutable motion authorization, in ROS seconds and warehouse coordinates."""
from dataclasses import dataclass


@dataclass(frozen=True)
class PathApproval:
    plan_time: float
    observation_time: float
    course_run_number: int
