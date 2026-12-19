"""Construct the sole kinematic movement coordinator before transport starts."""
from drone_sorting.control.motion_controller import MotionController


def create_motion_coordinator() -> MotionController:
    return MotionController()
