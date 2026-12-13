"""Unloaded v10 cylinder comparison. Offline only, with no reservation or motion authority."""
from dataclasses import dataclass
import itertools
import math

import numpy as np

from drone_sorting.mapping.observations import rotate, vector
from drone_sorting.mapping.study_geometry import AssemblyShape


@dataclass(frozen=True)
class Cylinder:
    radius: float
    bottom: float
    top: float

    @property
    def rotation_radius(self):
        return math.hypot(self.radius, max(abs(self.bottom), abs(self.top)))

    def inside(self, cells, root, rotation, size):
        """A convex cylinder contains a whole voxel iff it contains all eight vertices."""
        indices = np.asarray(list(cells), dtype=int).reshape(-1, 3)
        axes = rotate(np.eye(3), rotation)
        inside = np.ones(len(indices), dtype=bool)
        for offset in itertools.product((0, 1), repeat=3):
            local = ((indices + offset) * size - root) @ axes.T
            inside &= (local[:, 2] >= self.bottom) & (local[:, 2] <= self.top)
            inside &= np.hypot(local[:, 0], local[:, 1]) <= self.radius
        return set(map(tuple, indices[inside].tolist()))

    def sweep(self, start, end, size, margin):
        """Level cylinder plus rounded margin. Bound the root path by its AABB.

        Exact for axis-aligned translations and level yaw. The caller pads for
        deviations from level, including the small tilt in recorded poses.
        """
        low = np.minimum(start, end).astype(float)
        high = np.maximum(start, end).astype(float)
        low[2] += self.bottom
        high[2] += self.top
        extent = np.array([self.radius, self.radius, 0]) + margin
        first = np.floor((low - extent) / size - 1e-8).astype(int)
        last = np.floor((high + extent) / size + 1e-8).astype(int)
        if math.prod(int(b-a+1) for a, b in zip(first, last)) > 500000:
            raise ValueError('Cylinder sweep exceeds bounded cell count')
        indices = np.array(list(itertools.product(*(range(a, b+1) for a, b in zip(first, last)))))
        gap = np.maximum(0, np.maximum(low - (indices+1)*size, indices*size - high))
        radial = np.maximum(0, np.hypot(gap[:, 0], gap[:, 1]) - self.radius)
        selected = np.hypot(radial, gap[:, 2]) <= margin + 1e-8
        return set(map(tuple, indices[selected].tolist()))


def measured_cylinder(survey, shape, configuration_hash):
    if survey['configuration_sha256'] != configuration_hash or shape.loaded:
        raise ValueError('Cylinder survey requires matching unloaded configuration')
    parts = survey['aircraft']
    if sum(p['name'] == 'Physics rotor swept region' for p in parts) != 4:
        raise ValueError('Missing rotor geometry')
    boxes = {box.name: box for box in shape.boxes}
    if set(boxes) != {'aircraft', 'gripper'} or len(shape.boxes) != 2:
        raise ValueError('Expected warehouse aircraft and gripper')
    for role, group in [('aircraft', parts), ('gripper', [survey['gripper']])]:
        # Convert Unity XYZ bounds to ROS body forward (-Z), left (X), up (Y).
        low = np.min([vector(p['minimum']) for p in group], axis=0)
        high = np.max([vector(p['maximum']) for p in group], axis=0)
        corners = boxes[role].corners
        if not (np.allclose(corners.min(axis=0), [-high[2], low[0], low[1]], atol=1e-5, rtol=0)
                and np.allclose(corners.max(axis=0), [-low[2], high[0], high[1]], atol=1e-5, rtol=0)):
            raise ValueError('Survey differs from recorded ' + role)
    for part in parts:
        corner = np.array(vector(part['corner']))
        if np.any(corner < vector(part['minimum'])) or np.any(corner > vector(part['maximum'])):
            raise ValueError('Cylinder witness outside component bounds')
    radii = [math.hypot(*vector(p['corner'], 'xz')) for p in parts]
    if not all(math.isfinite(r) for r in radii) or not math.isclose(max(radii), survey['radius'], abs_tol=1e-6):
        raise ValueError('Invalid cylinder radius')
    # Round outwards to millimetres to cover Unity transform roundoff.
    vertical = boxes['aircraft'].corners[:, 2]
    return Cylinder(math.ceil(max(radii)*1000)/1000, math.floor(min(vertical)*1000)/1000,
                    math.ceil(max(vertical)*1000)/1000)


def compare(survey, shape, record, evidence, size, configuration_hash):
    cylinder = measured_cylinder(survey, shape, configuration_hash)
    gripper = AssemblyShape([box for box in shape.boxes if box.name == 'gripper'], False)
    root = np.array(vector(record['root']))
    rotation = np.array(vector(record['body_rotation'], 'xyzw'))
    rotation /= np.linalg.norm(rotation)
    # A world-Z turn preserves tilt. Bound distance from the level solid by
    # the chord of the up-vector angle, scaled to the most distant point.
    tilt = np.linalg.norm(rotate([(0, 0, 1)], rotation)[0] - [0, 0, 1])
    level_error = tilt * cylinder.rotation_radius
    queries = [('forward', root + .25 * rotate([(1, 0, 0)], rotation)[0], rotation, 0),
               ('descent', root - [0, 0, .1], rotation, 0)]
    for yaw in (0, 7, 10, 45):
        half = math.radians(-yaw) / 2
        delta = np.array([0, 0, math.sin(half)])
        turned = np.r_[math.cos(half)*rotation[:3] + rotation[3]*delta + np.cross(delta, rotation[:3]),
                       math.cos(half)*rotation[3] - np.dot(delta, rotation[:3])]
        queries.append((f'yaw_{yaw}', root, turned, 0))
    for cm in (10, 25, 35):
        for degrees in (0, 3, 6):
            queries.append((f'pickup_{cm}cm_{degrees}deg', root + [0, cm/100, 0], rotation, degrees))

    results = {}
    for name, end, turned, degrees in queries:
        chord = 2 * math.sin(math.radians(degrees)/2)
        box_cells = shape.swept_cells(root, rotation, end, turned, size, .25 + chord*shape.radius)
        margin = .25 + chord*max(cylinder.rotation_radius, gripper.radius)
        round_cells = cylinder.sweep(root, end, size, margin + level_error)
        round_cells |= gripper.swept_cells(root, rotation, end, turned, size, margin)
        results[name] = {}
        for label, cells in [('box', box_cells), ('cylinder', round_cells)]:
            occupied = sorted(c for c in cells if evidence.get(c) == 'occupied')
            unknown = {c for c in cells if evidence.get(c) not in ('occupied', 'free')}
            if label == 'box':
                inside = shape.interior_cells(unknown, root, rotation, size)
            else:
                inside = cylinder.inside(unknown, root, rotation, size)
                inside |= gripper.interior_cells(unknown, root, rotation, size)
            results[name][label] = dict(cells=len(cells), occupied=len(occupied),
                internal=len(inside), exposed=len(unknown - inside),
                occupied_samples=occupied[:5], exposed_samples=sorted(unknown - inside)[:5])
    return dict(radius_m=cylinder.radius, bottom_m=cylinder.bottom, top_m=cylinder.top,
                survey_conflicts=survey['conflicts'], queries=results,
                scope='Unloaded geometry sensitivity only. No validated stop or motion approval.')
