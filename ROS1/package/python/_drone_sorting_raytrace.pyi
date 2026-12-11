"""Catkin-built optional CPython traversal kernel (no NumPy C API dependency)."""
from typing import Sequence
import numpy as np

def free_mask(points: np.ndarray, start: Sequence[float], resolution: float, bounds: Sequence[int]) -> bytearray: ...
