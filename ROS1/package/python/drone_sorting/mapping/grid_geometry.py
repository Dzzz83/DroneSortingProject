"""Shared grid costs, connectors and route geometry; no route search or authorization."""
import itertools
import math

from drone_sorting.control.axial_motion import axial_direction


CARDINAL = ((1, 0), (0, 1), (-1, 0), (0, -1))
DIAGONAL = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def neighbors(cell, axial_only=False):
    """Eight horizontal edges plus separate vertical steps for 3D searches."""
    x, y, *height = cell
    for dx, dy in CARDINAL if axial_only else CARDINAL + DIAGONAL:
        yield (x + dx, y + dy, *height)
    if height:
        yield (x, y, height[0] + 1)
        yield (x, y, height[0] - 1)


def octile(a, b):
    """Obstacle-free grid distance in cells, also the cost of adjacent steps."""
    dx, dy = abs(a[0]-b[0]), abs(a[1]-b[1])
    vertical = abs(a[2]-b[2]) if len(a) == 3 else 0
    return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy) + vertical


def level_connector(start, goal, sweep_free):
    if start[2] != goal[2] or not sweep_free(start, goal):
        return ()
    return (start,) if start == goal else (start, goal)


def shortcut_path(raw, sweep_free):
    """Skip only within a level run. Input edges have already passed clearance."""
    path = [raw[0]]
    index = 0
    while index < len(raw) - 1:
        end = index
        while end + 1 < len(raw) and raw[end + 1][2] == raw[index][2]:
            end += 1
        for candidate in range(end, index + 1, -1):
            if sweep_free(raw[index], raw[candidate]):
                index = candidate
                break
        else:
            index += 1
        path.append(raw[index])
    return tuple(path)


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
