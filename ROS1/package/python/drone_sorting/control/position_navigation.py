"""Select ordinary position steps, with optional heuristic obstacle avoidance.

No ROS publishing or trajectory protocol lives here. Coordinates are metres in
ROS warehouse axes (X/Y horizontal, Z up); heading is in radians.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from drone_sorting.control.heuristic_avoidance import HeuristicAvoidance


Position = Tuple[float, float, float]


def calculate_target_distance_and_direction(
    command_position: Position, target_position: Position
) -> Tuple[float, Position]:
    """Return target distance and unit direction; identical positions give zeros."""
    delta_x = target_position[0] - command_position[0]
    delta_y = target_position[1] - command_position[1]
    delta_z = target_position[2] - command_position[2]
    distance = math.sqrt(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z)
    if distance == 0:
        return 0.0, (0.0, 0.0, 0.0)
    return distance, (delta_x / distance, delta_y / distance, delta_z / distance)


@dataclass(frozen=True)
class PositionMovement:
    next_position: Position
    action: str
    heading: Optional[float] = None


class PositionNavigation:
    ARRIVAL_DISTANCE = 0.01
    HORIZONTAL_DIRECTION_TOLERANCE = 0.001

    def __init__(self, *, enable_heuristic=False):
        self.enable_heuristic = enable_heuristic
        self.heuristic_avoidance = HeuristicAvoidance()

    def reset(self):
        self.heuristic_avoidance.reset()

    def observe_progress(self, physical_position: Position, target_position: Position, now: float):
        """Observe physical travel separately from commanded position stepping."""
        if not self.enable_heuristic or math.hypot(
                target_position[0] - physical_position[0],
                target_position[1] - physical_position[1]) <= self.ARRIVAL_DISTANCE:
            self.heuristic_avoidance.pause_progress()
            return False
        return self.heuristic_avoidance.observe_progress(physical_position, target_position, now)

    def next_movement(self, command_position: Position, target_position: Position,
                      obstacle_distances, step_distance, *, use_obstacle_avoidance=True):
        distance, target_direction = calculate_target_distance_and_direction(
            command_position, target_position)
        if distance <= self.ARRIVAL_DISTANCE:
            return PositionMovement(command_position, "FORWARD")

        if self.enable_heuristic and use_obstacle_avoidance:
            action = self.heuristic_avoidance.choose_action(
                obstacle_distances, target_position, command_position)
        else:
            action = "FORWARD"
        movement_direction = self.heuristic_avoidance.movement_direction(
            action, target_direction, obstacle_distances)
        if movement_direction is None:
            return PositionMovement(command_position, action)
        if action == "FORWARD":
            step_distance = min(step_distance, distance)
        move_x, move_y, move_z = movement_direction
        next_position = (
            command_position[0] + move_x * step_distance,
            command_position[1] + move_y * step_distance,
            command_position[2] + move_z * step_distance,
        )
        heading = None
        if math.sqrt(move_x * move_x + move_y * move_y) > self.HORIZONTAL_DIRECTION_TOLERANCE:
            heading = math.atan2(move_y, move_x)
        return PositionMovement(next_position, action, heading)
