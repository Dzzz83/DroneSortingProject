"""One ROS-only movement instruction; positions are ROS X/Y horizontal, Z up.

TRAVEL uses configured obstacle avoidance. POSITION is precise package positioning.
HOLD cancels movement. The timestamp bounds the lifetime of the whole instruction.
"""

from dataclasses import dataclass
import json
import math
from typing import Optional, Tuple


@dataclass(frozen=True)
class MovementRequest:
    mode: str
    target: Tuple[float, float, float]
    speed: float
    issued_time: float
    requires_package: bool = False
    reset_sequence: Optional[int] = None

    def encode(self):
        return json.dumps(self.__dict__, allow_nan=False)

    @classmethod
    def decode(cls, payload, now, maximum_speed):
        try:
            data = json.loads(payload)
            target = data["target"]
            speed, issued_time = data["speed"], data["issued_time"]
            requires_package = data["requires_package"]
            sequence = data["reset_sequence"]
            if (data["mode"] not in ("TRAVEL", "POSITION", "HOLD")
                    or not isinstance(target, list) or len(target) != 3
                    or any(type(value) not in (int, float) or not math.isfinite(value)
                           for value in (*target, speed, issued_time))
                    or not 0 <= speed <= maximum_speed or not 0 <= now - issued_time <= 0.5
                    or (data["mode"] == "HOLD" and speed != 0)
                    or type(requires_package) is not bool
                    or (sequence is not None and (type(sequence) is not int or sequence < 0))):
                raise ValueError("invalid movement request")
            return cls(data["mode"], tuple(target), speed, issued_time, requires_package, sequence)
        except (KeyError, TypeError, OverflowError) as error:
            raise ValueError("invalid movement request") from error
