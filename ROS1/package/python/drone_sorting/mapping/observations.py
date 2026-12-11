"""ROS-independent world-space rays and coordinate calculations for replay and mapping."""
from dataclasses import dataclass

import numpy as np

from drone_sorting.perception.camera_geometry import transform_point


def vector(data, names='xyz'):
    return tuple(float(data[name]) for name in names)


def rotate(points, quaternion):
    axes = [transform_point(axis, (0, 0, 0), quaternion)
            for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return np.asarray(points) @ np.column_stack(axes).T


@dataclass(frozen=True)
class RayObservation:
    stamp: float
    position: tuple
    quaternion: tuple
    drone_position: tuple
    points: np.ndarray
    ranges: np.ndarray
    hits: np.ndarray
    clear_range: np.ndarray

    def sampled_rays(self, _stride, include_clear_range=False):
        # Cloud already follows the declared beam grid; camera pixel stride does not apply.
        selected = np.ones(len(self.points), dtype=bool) if include_clear_range else ~self.clear_range
        return self.points[selected], self.ranges[selected], self.hits[selected]


