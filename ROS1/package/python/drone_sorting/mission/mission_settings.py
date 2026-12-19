"""Compose delivery settings from private ROS parameters without changing defaults."""

from drone_sorting.interfaces.parameters import read_float, read_int
from drone_sorting.mission.delivery_guidance import DeliverySettings, ObservationAccessSettings
from drone_sorting.mission.pickup_guidance import PickupSettings


def _read_float_parameter(name: str, default: float, *, positive: bool = False) -> float:
    number = read_float(name, default)
    if positive and number <= 0:
        raise ValueError("Parameter ~" + name + " must be positive")
    return number


def _load_pickup_settings() -> PickupSettings:
    defaults = PickupSettings()
    arrival_tolerance = _read_float_parameter("arrival_tolerance", defaults.arrival_tolerance, positive=True)
    return PickupSettings(
        mount_offset=_read_float_parameter("mount_offset", defaults.mount_offset, positive=True),
        approach_clearance=_read_float_parameter("approach_clearance", defaults.approach_clearance, positive=True),
        lift_clearance=_read_float_parameter("lift_clearance", defaults.lift_clearance, positive=True),
        arrival_tolerance=arrival_tolerance,
        grasp_tolerance=_read_float_parameter("grasp_tolerance", arrival_tolerance, positive=True),
        association_radius=_read_float_parameter("association_radius", defaults.association_radius, positive=True),
        stability_tolerance=_read_float_parameter("stability_tolerance", defaults.stability_tolerance, positive=True),
        required_observations=read_int("required_observations", defaults.required_observations, positive=True),
        maximum_age=_read_float_parameter("maximum_age", defaults.maximum_age, positive=True),
        observation_timeout=_read_float_parameter("observation_timeout", defaults.observation_timeout, positive=True),
        loss_timeout=_read_float_parameter("loss_timeout", defaults.loss_timeout, positive=True),
        phase_timeout=_read_float_parameter("phase_timeout", defaults.phase_timeout, positive=True),
        pickup_timeout=_read_float_parameter("pickup_timeout", defaults.pickup_timeout, positive=True),
        approach_speed=_read_float_parameter("approach_speed", defaults.approach_speed, positive=True),
        descent_speed=_read_float_parameter("descent_speed", defaults.descent_speed, positive=True),
        lift_speed=_read_float_parameter("lift_speed", defaults.lift_speed, positive=True),
    )


def _load_delivery_settings() -> DeliverySettings:
    defaults = DeliverySettings()
    return DeliverySettings(
        dropoff_x=_read_float_parameter("dropoff_x", defaults.dropoff_x),
        dropoff_y=_read_float_parameter("dropoff_y", defaults.dropoff_y),
        release_height=_read_float_parameter("release_height", defaults.release_height),
        carry_height=_read_float_parameter("carry_height", defaults.carry_height),
        carry_speed=_read_float_parameter("carry_speed", defaults.carry_speed),
        lowering_speed=_read_float_parameter("lowering_speed", defaults.lowering_speed),
        travel_timeout=_read_float_parameter("travel_timeout", defaults.travel_timeout),
        drop_timeout=_read_float_parameter("drop_timeout", defaults.drop_timeout),
        settle_time=_read_float_parameter("settle_time", defaults.settle_time),
    )


def _load_access_settings() -> ObservationAccessSettings:
    defaults = ObservationAccessSettings()
    return ObservationAccessSettings(
        observation_x=_read_float_parameter("observation_x", defaults.observation_x),
        observation_y=_read_float_parameter("observation_y", defaults.observation_y),
        observation_height=_read_float_parameter("observation_height", defaults.observation_height),
        access_speed=_read_float_parameter("access_speed", defaults.access_speed),
        access_timeout=_read_float_parameter("access_timeout", defaults.access_timeout),
        hover_time=_read_float_parameter("hover_time", defaults.hover_time),
    )


