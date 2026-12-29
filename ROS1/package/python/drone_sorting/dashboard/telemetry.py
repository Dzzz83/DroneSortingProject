"""Bounded input validation for the dashboard's physical observations and map."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Dict, Tuple


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Expected a finite number")
    return float(value)


def integer(value):
    if type(value) is not int or value < 0:
        raise ValueError("Expected a nonnegative integer")
    return value


def text(value):
    if not isinstance(value, str) or not value or len(value) > 256:
        raise ValueError("Expected a bounded nonempty string")
    return value


def vector(value, axes="xyz"):
    if isinstance(value, dict):
        return tuple(number(value[axis]) for axis in axes)
    if not isinstance(value, (tuple, list)) or len(value) != len(axes):
        raise ValueError("Invalid vector dimensions")
    return tuple(number(component) for component in value)


def decode_object(payload):
    if not isinstance(payload, str) or len(payload) > 32768:
        raise ValueError("Observation exceeds limit")
    value = json.loads(payload)
    if not isinstance(value, dict):
        raise ValueError("Expected an object")
    return value


@dataclass(frozen=True)
class Telemetry:
    session: str
    reset: int
    sequence: int
    stamp: float
    elapsed: float
    simulation_time: float
    position: Tuple[float, ...]
    orientation: Tuple[float, ...]
    layout_id: str
    layout_revision: str

    @property
    def identity(self):
        return self.session, self.reset

    @classmethod
    def decode(cls, payload):
        data = decode_object(payload)
        if type(data.get("schema_version")) is not int or data["schema_version"] != 1:
            raise ValueError("Unsupported telemetry version")
        if data.get("frame_id") != "warehouse":
            raise ValueError("Unsupported coordinate frame")
        orientation = vector(data["orientation"], "xyzw")
        if abs(sum(value*value for value in orientation)-1) > .02:
            raise ValueError("Invalid body orientation")
        elapsed = number(data["session_elapsed_s"])
        revision = data.get("layout_revision", "")
        if elapsed < 0 or not isinstance(revision, str) or len(revision) > 128:
            raise ValueError("Invalid source time/layout revision")
        return cls(text(data["unity_session_id"]), integer(data["reset_sequence"]),
                   integer(data["sample_sequence"]), number(data["stamp_utc_s"]), elapsed,
                   number(data["simulation_time_s"]), vector(data["position"]), orientation,
                   text(data["layout_id"]), revision)


def load_course(path):
    source = Path(path)
    if source.stat().st_size > 2*1024*1024:
        raise ValueError("Course map exceeds 2 MiB")
    data = json.loads(source.read_text())
    if data.get("schema_version") != 1 or data.get("frame_id") != "warehouse":
        raise ValueError("Unsupported course map")
    text(data["layout_id"])
    text(data["revision"])
    for name in ("bounds", "fit_bounds"):
        bounds = vector(data[name], "xyzw")
        if bounds[0] >= bounds[2] or bounds[1] >= bounds[3]:
            raise ValueError("Invalid course bounds")
    if not isinstance(data["shapes"], list) or not 1 <= len(data["shapes"]) <= 5000:
        raise ValueError("Invalid shape count")
    for shape in data["shapes"]:
        text(shape["id"])
        text(shape["label"])
        if shape["kind"] not in ("wall", "obstacle", "overhead"):
            raise ValueError("Invalid shape classification")
        # Round yard equipment exports 40 vertices along its outer rim.
        if not 3 <= len(shape["points"]) <= 64:
            raise ValueError("Invalid footprint")
        for point in shape["points"]:
            vector(point, "xy")
        if number(shape["z_min"]) > number(shape["z_max"]):
            raise ValueError("Invalid height range")
    for landmark in data["landmarks"]:
        text(landmark["label"])
        vector(landmark["position"])
    return data


def decode_ppo_visual(payload: Any) -> Dict[str, Any]:
    """Validate display-only /drone/ppo/visual payloads without normalizing bad data."""
    if not isinstance(payload, dict):
        raise ValueError("Expected an object")
    session = text(payload["session"])
    reset_sequence = integer(payload["reset_sequence"])
    stamp = number(payload["stamp"])
    if stamp < 0:
        raise ValueError("Negative PPO visual timestamp")
    active = payload.get("active")
    if type(active) is not bool:
        raise ValueError("Invalid PPO visual active flag")
    reason = text(payload["reason"])
    heading_rad = number(payload["heading_rad"])
    chosen_turn_deg = number(payload["chosen_turn_deg"])
    raw_slices = payload["slice_probs"]
    if not isinstance(raw_slices, (list, tuple)) or len(raw_slices) != 5:
        raise ValueError("Expected 5 PPO slice probabilities")
    slice_probs = tuple(number(value) for value in raw_slices)
    if any(not 0.0 <= value <= 1.0 for value in slice_probs):
        raise ValueError("PPO slice probabilities must be in [0, 1]")
    total = sum(slice_probs)
    if active:
        if not math.isclose(total, 1.0, rel_tol=0.0, abs_tol=1e-4):
            raise ValueError("Active PPO slice probabilities must sum to 1")
    elif not (all(value == 0.0 for value in slice_probs)
              or math.isclose(total, 1.0, rel_tol=0.0, abs_tol=1e-4)):
        raise ValueError("Invalid inactive PPO slice probabilities")
    result: Dict[str, Any] = dict(
        session=session,
        reset_sequence=reset_sequence,
        stamp=stamp,
        active=active,
        reason=reason,
        heading_rad=heading_rad,
        chosen_turn_deg=chosen_turn_deg,
        slice_probs=slice_probs,
    )
    has_move = "move_prob" in payload
    has_wait = "wait_prob" in payload
    if has_move != has_wait:
        raise ValueError("move_prob and wait_prob must appear together")
    if has_move:
        move_prob = number(payload["move_prob"])
        wait_prob = number(payload["wait_prob"])
        if not (0.0 <= move_prob <= 1.0 and 0.0 <= wait_prob <= 1.0):
            raise ValueError("Move/Wait probabilities must be in [0, 1]")
        pair_total = move_prob + wait_prob
        if active:
            if not math.isclose(pair_total, 1.0, rel_tol=0.0, abs_tol=1e-4):
                raise ValueError("Active Move/Wait probabilities must sum to 1")
        elif not ((move_prob == 0.0 and wait_prob == 0.0)
                  or math.isclose(pair_total, 1.0, rel_tol=0.0, abs_tol=1e-4)):
            raise ValueError("Invalid inactive Move/Wait probabilities")
        result["move_prob"] = move_prob
        result["wait_prob"] = wait_prob
    return result
