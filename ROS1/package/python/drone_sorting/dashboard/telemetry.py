"""Bounded input validation for the dashboard's physical observations and map."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Tuple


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
        if not 3 <= len(shape["points"]) <= 16:
            raise ValueError("Invalid footprint")
        for point in shape["points"]:
            vector(point, "xy")
        if number(shape["z_min"]) > number(shape["z_max"]):
            raise ValueError("Invalid height range")
    for landmark in data["landmarks"]:
        text(landmark["label"])
        vector(landmark["position"])
    return data
