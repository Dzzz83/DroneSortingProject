"""Rule-based horizontal obstacle bypassing, independent of ROS transport.

Positions and direction vectors use ROS warehouse axes: X/Y horizontal, Z vertical.
The seven sensor distances are front, upper-front, lower-front, left, right, up,
and down; -1 means no obstacle detected within range.
"""

import math


class HeuristicAvoidance:
    PROGRESS_DISTANCE = 0.5
    NO_PROGRESS_TIMEOUT = 30.0

    def __init__(self):
        self.safe_distance = 2.5
        self.minimum_gap_width = 4.0
        self.maximum_divergence_distance = 2.5
        self.reset()

    def reset(self):
        """Start a new travel leg, including its recovery history."""
        self.preferred_direction = "RIGHT"
        self.is_recovering = False
        self.credited_distance = None
        self.no_progress_seconds = 0.0
        self.last_progress_sample_time = None
        self.last_switch_elapsed_seconds = None
        self.clear_bypass()

    def clear_bypass(self):
        """Forget one bypass without losing the travel leg's recovery history."""
        self.bypass_direction = None
        self.gap_start_position = None
        self.closest_target_distance = float("inf")

    def pause_progress(self):
        self.last_progress_sample_time = None

    def observe_progress(self, physical_position, target_position, now):
        """Credit measured horizontal progress; return whether preference switched.

        Explicit monotonic seconds keep this logic independent of ROS. Gaps over
        0.5 s do not count as observed active travel, nor do backward clock jumps.
        """
        distance = math.hypot(target_position[0] - physical_position[0],
                              target_position[1] - physical_position[1])
        previous_time = self.last_progress_sample_time
        self.last_progress_sample_time = now
        if self.credited_distance is None or self.credited_distance - distance >= self.PROGRESS_DISTANCE:
            self.credited_distance = distance
            self.no_progress_seconds = 0.0
            return False
        if previous_time is not None and 0 <= now - previous_time <= 0.5:
            self.no_progress_seconds += now - previous_time
        if self.no_progress_seconds < self.NO_PROGRESS_TIMEOUT:
            return False
        self.preferred_direction = "LEFT" if self.preferred_direction == "RIGHT" else "RIGHT"
        self.is_recovering = True
        self.last_switch_elapsed_seconds = self.no_progress_seconds
        self.no_progress_seconds = 0.0
        self.clear_bypass()
        return True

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
            self.clear_bypass()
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
                self.clear_bypass()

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
                self.clear_bypass()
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

                self.clear_bypass()
                return "FORWARD"

            if self.bypass_direction is not None:
                self.gap_start_position = None
                return self.bypass_direction

        # Recovery holds for a blocked preferred side rather than immediately
        # returning to the direction that just failed to make progress.
        if front_blocked:
            preferred_side = self.preferred_direction.lower()
            alternative = "LEFT" if self.preferred_direction == "RIGHT" else "RIGHT"
            if not is_blocked(sensors[preferred_side], self.safe_distance):
                self.bypass_direction = self.preferred_direction
            elif not self.is_recovering and not is_blocked(sensors[alternative.lower()], self.safe_distance):
                self.bypass_direction = alternative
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
