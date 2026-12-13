"""Shared axial connectors and route geometry; no route search or authorization."""
import itertools

from drone_sorting.control.axial_motion import axial_direction


def axial_connector(start, goal, sweep_free, allow_vertical=False):
    """Try coordinate orders, certifying the actual legs rather than a diagonal."""
    axes = [i for i in range(3) if start[i] != goal[i]]
    if 2 in axes and not allow_vertical:
        return ()
    for order in itertools.permutations(axes):
        path = [start]
        for axis in order:
            point = list(path[-1])
            point[axis] = goal[axis]
            if not sweep_free(path[-1], tuple(point)):
                break
            path.append(tuple(point))
        else:
            return tuple(path)
    return ()


def merge_straight_legs(points):
    path = []
    for point in points:
        if path and point == path[-1]:
            continue
        if len(path) >= 2 and axial_direction(path[-2], path[-1]) == axial_direction(path[-1], point):
            path.pop()
        path.append(point)
    return tuple(path)
