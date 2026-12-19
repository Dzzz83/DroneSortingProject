"""Coordinate travel, pickup and existing dropoff without Unity ground truth."""

import math
from dataclasses import dataclass

from drone_sorting.mission.pickup_guidance import PickupGuidance
from drone_sorting.mission.travel_guidance import TravelGuidance
from drone_sorting.mission.dropoff_guidance import DropoffGuidance
from drone_sorting.navigation.guidance import NavigationGuidance


@dataclass
class DeliverySettings:
    # Warehouse ROS coordinates: X/Y horizontal, Z vertical. Heights refer to drone root.
    dropoff_x: float = 12.0
    dropoff_y: float = 55.0
    release_height: float = 1.4
    carry_height: float = 6.0
    carry_speed: float = 0.5
    lowering_speed: float = 0.2
    travel_timeout: float = 120.0
    drop_timeout: float = 5.0
    settle_time: float = 2.0

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError("Delivery settings must be finite")
        positive = (self.release_height, self.carry_height, self.carry_speed,
                    self.lowering_speed, self.travel_timeout, self.drop_timeout, self.settle_time)
        if min(positive) <= 0 or self.carry_height <= self.release_height:
            raise ValueError("Delivery needs positive limits and carry height above release height")


@dataclass
class ObservationAccessSettings:
    # ROS warehouse coordinates: X/Y horizontal, Z vertical.
    observation_x: float = 34.0
    observation_y: float = 25.0
    observation_height: float = 6.0
    access_speed: float = 0.5
    access_timeout: float = 60.0
    hover_time: float = 1.0

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError("Observation access settings must be finite")
        if min(self.observation_height, self.access_speed, self.access_timeout, self.hover_time) <= 0:
            raise ValueError("Observation access limits must be positive")


class DeliveryGuidance:
    """Own the mission sequence; each handler owns only its active operation.

    Detailed phase names remain diagnostic output. Movement selection uses the
    explicit movement field, never those names or a history of status messages.
    """

    def __init__(self, pickup_settings=None, delivery_settings=None, access_settings=None,
                 stop_after_pickup=False, navigate_after_pickup=False,
                 require_delivery_confirmation=False, delivery_confirmation_timeout=10.0):
        self.pickup = PickupGuidance(pickup_settings)
        self.delivery = delivery_settings or DeliverySettings()
        self.access = access_settings
        self.stop_after_pickup = stop_after_pickup
        self.navigate_after_pickup = navigate_after_pickup
        self.require_delivery_confirmation = require_delivery_confirmation
        self.stage = "TRAVEL_TO_PICKUP" if access_settings else "PICKUP"
        self.reason = None
        self.pickup_started_time = None
        self.travel = None
        if access_settings:
            access = access_settings
            self.travel = TravelGuidance(
                (access.observation_x, access.observation_y, access.observation_height),
                speed=access.access_speed, timeout=access.access_timeout,
                arrival_tolerance=self.pickup.settings.arrival_tolerance,
                ascent_phase="ASCEND_TO_OBSERVATION", travel_phase="GO_TO_OBSERVATION",
                hover_phase="HOVER", hover_time=access.hover_time)
        self.navigation = None
        if navigate_after_pickup:
            settings = self.delivery
            self.navigation = NavigationGuidance(
                (settings.dropoff_x, settings.dropoff_y, settings.carry_height),
                timeout=settings.travel_timeout)
        self.dropoff = DropoffGuidance(
            self.delivery, self.pickup.settings.arrival_tolerance,
            require_delivery_confirmation=require_delivery_confirmation,
            delivery_confirmation_timeout=delivery_confirmation_timeout)

    @property
    def center(self):
        return self.pickup.center

    @property
    def phase(self):
        """Existing diagnostic phase, independent of the movement interface."""
        if self.stage in ("FAILED", "COMPLETE", "HOLD_AT_DROPOFF"):
            return self.stage
        if self.stage == "PICKUP" or self.stage == "HOLD_AFTER_PICKUP":
            return self.pickup.phase
        if self.stage == "DROPOFF":
            return self.dropoff.phase
        if self.stage == "TRAVEL_TO_DROPOFF" and self.navigation is not None:
            return "NAVIGATE_TO_DROPOFF"
        return self.travel.phase if self.travel is not None else "OBSERVE"

    def fail(self, reason):
        # Preserve the first failure cause and a completed mission's final result.
        if self.stage in ("FAILED", "COMPLETE"):
            return
        self.stage, self.reason = "FAILED", reason

    def observe(self, payload, now):
        if self.stage != "PICKUP":
            return
        if self.pickup_started_time is not None:
            stamp = payload.get("stamp", {})
            acquired = stamp.get("secs", 0) + stamp.get("nsecs", 0) / 1e9
            if acquired < self.pickup_started_time:
                self.pickup.invalidate_observation()
                return
        self.pickup.observe(payload, now)

    def invalidate_observation(self):
        self.pickup.invalidate_observation()

    def acknowledge(self, status, now):
        if self.stage == "PICKUP":
            self.pickup.acknowledge(status, now)
        elif self.stage == "DROPOFF":
            self.dropoff.acknowledge(status, now)

    def _hold_command(self, position):
        return {"target": position, "speed": 0.0, "action": "", "phase": self.phase,
                "reason": self.reason, "movement": "HOLD", "requires_package": False}

    def _start_delivery_travel(self, now):
        self.stage = "TRAVEL_TO_DROPOFF"
        if self.navigation is None:
            settings = self.delivery
            self.travel = TravelGuidance(
                (settings.dropoff_x, settings.dropoff_y, settings.carry_height),
                speed=settings.carry_speed, timeout=settings.travel_timeout,
                arrival_tolerance=self.pickup.settings.arrival_tolerance,
                ascent_phase="CARRY_ASCEND", travel_phase="CARRY")
            self.travel.phase_started = now

    def update_command(self, position, now, delivery_confirmed=False):
        if self.stage in ("FAILED", "COMPLETE", "HOLD_AFTER_PICKUP", "HOLD_AT_DROPOFF"):
            return self._hold_command(position)
        if self.stage == "TRAVEL_TO_PICKUP":
            return self._travel_to_pickup(position, now)
        if self.stage == "PICKUP":
            return self._pick_up(position, now)
        if self.stage == "TRAVEL_TO_DROPOFF":
            return self._travel_to_dropoff(position, now)
        if self.stage == "DROPOFF":
            return self._drop_off(position, now, delivery_confirmed)
        raise RuntimeError("Unknown mission stage: " + self.stage)

    def _travel_to_pickup(self, position, now):
        travel = self.travel
        if travel is None:
            raise RuntimeError("Travel to pickup needs observation access settings")
        command = travel.update_command(position, now)
        if travel.failure_reason:
            self.fail(travel.failure_reason)
            return self._hold_command(position)
        if travel.is_finished:
            self.stage = "PICKUP"
            self.pickup_started_time = now
            self.pickup.transition("OBSERVE", now)
            return self._hold_command(position)
        return dict(command, movement="TRAVEL", requires_package=False)

    def _pick_up(self, position, now):
        command = self.pickup.update_command(position, now)
        if self.pickup.phase == "FAILED":
            self.fail(self.pickup.reason)
            return self._hold_command(position)
        if self.pickup.phase == "VERIFIED":
            if self.stop_after_pickup and not self.navigate_after_pickup:
                self.stage = "HOLD_AFTER_PICKUP"
            else:
                self._start_delivery_travel(now)
            # One stopped update before the next operation supplies its target.
            return self._hold_command(position)
        return dict(command, movement="POSITION", requires_package=(
            self.require_delivery_confirmation and self.pickup.phase == "LIFT"))

    def _travel_to_dropoff(self, position, now):
        if self.navigation is not None:
            target, status = self.navigation.update(now)
            if status["state"] == "FAILED":
                self.fail(status["reason"])
                return self._hold_command(position)
            if status["state"] == "ARRIVED":
                self.stage, self.reason = "HOLD_AT_DROPOFF", "destination_reached"
                return self._hold_command(position)
            return {"target": position if target is None else target,
                    "speed": 0.0 if target is None else self.delivery.carry_speed,
                    "action": "", "phase": self.phase, "reason": status["reason"],
                    "movement": "TRAVEL", "requires_package": True}
        travel = self.travel
        if travel is None:
            raise RuntimeError("Delivery travel was not initialized")
        command = travel.update_command(position, now)
        if travel.failure_reason:
            self.fail(travel.failure_reason)
            return self._hold_command(position)
        if travel.is_finished:
            self.stage = "DROPOFF"
            self.dropoff.phase_started = now
            return self._hold_command(position)
        return dict(command, movement="TRAVEL", requires_package=True)

    def _drop_off(self, position, now, delivery_confirmed):
        command = self.dropoff.update_command(position, now, delivery_confirmed)
        if self.dropoff.phase == "FAILED":
            self.fail(self.dropoff.reason)
            return self._hold_command(position)
        if self.dropoff.phase == "COMPLETE":
            self.stage = "COMPLETE"
        return dict(command, movement="POSITION", requires_package=(
            self.require_delivery_confirmation and self.dropoff.phase == "LOWER"))
