"""Select the sole command publisher for the motion node before creating transport."""
from typing import Union

from drone_sorting.control.motion_controller import MotionController
from drone_sorting.control.motion_settings import load_flight_profile
from drone_sorting.control.physics_ros import PhysicsRos


def create_motion_coordinator() -> Union[MotionController, PhysicsRos]:
    profile = load_flight_profile()
    if profile == "warehouse_hold":
        return PhysicsRos(hold_only=True)
    if profile == "physics_bench":
        return PhysicsRos()
    return MotionController()
