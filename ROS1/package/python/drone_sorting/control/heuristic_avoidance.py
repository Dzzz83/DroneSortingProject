"""Rule-based horizontal obstacle bypassing, independent of ROS transport.

Positions and direction vectors use ROS warehouse axes: X/Y horizontal, Z vertical.
The seven sensor distances are front, upper-front, lower-front, left, right, up,
and down; -1 means no obstacle detected within range.
"""

import math


class HeuristicAvoidance:
    def __init__(self):
        self.safe_distance = 2.5
        self.minimum_gap_width = 4.0
        self.maximum_divergence_distance = 2.5
        self.reset()

    def reset(self):
        """Forget the current bypass and its progress."""
        self.bypass_direction = None
        self.gap_start_position = None
        self.closest_target_distance = float("inf")

    @staticmethod
    def horizontal_sensors(obstacle_distances):
        """Select the horizontal readings from the seven-distance sensor array."""
        sensors = {name: -1.0 for name in ("front", "left", "right")}
        if obstacle_distances:
            sensors.update(front=obstacle_distances[0], left=obstacle_distances[3],
                           right=obstacle_distances[4])
        return sensors

    def choose_action(self, obstacle_distances, target_position, command_position):
        """Choose FORWARD, RIGHT, LEFT or HOLD while remembering bypass progress."""
        if not obstacle_distances:
            self.bypass_direction = None
            self.gap_start_position = None
            return "FORWARD"

        sensors = self.horizontal_sensors(obstacle_distances)
        front = sensors["front"]

        def is_blocked(obstacle_distance, threshold):
            return 0.0 <= obstacle_distance <= threshold

        front_blocked = is_blocked(front, self.safe_distance)
        # A latched turn can become blocked while following the wall. Check it
        # before gap-width or divergence logic can return another movement.
        if self.bypass_direction is not None:
            side = "right" if self.bypass_direction == "RIGHT" else "left"
            if is_blocked(sensors[side], self.safe_distance):
                self.reset()

        if target_position is None or command_position is None:
            return "HOLD"

        # Current 2D distance to target_position
        target_delta_x = target_position[0] - command_position[0]
        target_delta_y = target_position[1] - command_position[1]
        target_distance = math.sqrt(target_delta_x * target_delta_x + target_delta_y * target_delta_y)

        # Continue a bypass until a usable opening or excessive divergence.
        if self.bypass_direction is not None:
            # Update closest distance record
            if target_distance < self.closest_target_distance:
                self.closest_target_distance = target_distance

            # Leave the wall when following it stops making progress.
            if target_distance > self.closest_target_distance + self.maximum_divergence_distance:
                self.reset()
                if not front_blocked:
                    return "FORWARD"

            # Check if front is clear
            if self.bypass_direction is not None and not front_blocked:
                if self.gap_start_position is None:
                    self.gap_start_position = command_position
                    return self.bypass_direction

                gap_delta_x = command_position[0] - self.gap_start_position[0]
                gap_delta_y = command_position[1] - self.gap_start_position[1]
                distance_along_gap = math.sqrt(gap_delta_x * gap_delta_x + gap_delta_y * gap_delta_y)

                if distance_along_gap < self.minimum_gap_width:
                    return self.bypass_direction

                self.reset()
                return "FORWARD"

            if self.bypass_direction is not None:
                self.gap_start_position = None
                return self.bypass_direction

        # Prefer the right side when starting a bypass.
        if front_blocked:
            if not is_blocked(sensors["right"], self.safe_distance):
                self.bypass_direction = "RIGHT"
            elif not is_blocked(sensors["left"], self.safe_distance):
                self.bypass_direction = "LEFT"
            else:
                return "HOLD"

            self.closest_target_distance = target_distance
            self.gap_start_position = None
            return self.bypass_direction

        return "FORWARD"

    def movement_direction(self, decision, target_direction, obstacle_distances):
        """Return a movement unit vector, or None when holding position."""
        if decision == "HOLD":
            return None
        if decision == "FORWARD":
            return target_direction

        target_direction_x, target_direction_y = target_direction[0], target_direction[1]
        length = math.sqrt(target_direction_x * target_direction_x + target_direction_y * target_direction_y)
        if length < 0.001:
            return target_direction

        target_direction_x, target_direction_y = target_direction_x / length, target_direction_y / length

        # Base tangent vector
        if decision == "RIGHT":
            base_x, base_y = target_direction_y, -target_direction_x
        else:  # LEFT
            base_x, base_y = -target_direction_y, target_direction_x

        # Bias lateral movement away from measured obstacles.
        sensors = self.horizontal_sensors(obstacle_distances)
        repulsion_x, repulsion_y = 0.0, 0.0

        # Sensor directional vectors relative to target_position vector
        sensor_directions = {
            "front": (-target_direction_x, -target_direction_y),
            "right": (-target_direction_y, target_direction_x),
            "left": (target_direction_y, -target_direction_x),
        }

        for key, (sensor_direction_x, sensor_direction_y) in sensor_directions.items():
            obstacle_distance = sensors[key]
            if 0.0 <= obstacle_distance < self.safe_distance:
                push = (self.safe_distance - obstacle_distance) / self.safe_distance
                repulsion_x += sensor_direction_x * push * 1.5
                repulsion_y += sensor_direction_y * push * 1.5

        move_x = base_x + repulsion_x
        move_y = base_y + repulsion_y

        direction_length = math.sqrt(move_x * move_x + move_y * move_y)
        if direction_length > 0.001:
            return (move_x / direction_length, move_y / direction_length, 0.0)

        return target_direction
