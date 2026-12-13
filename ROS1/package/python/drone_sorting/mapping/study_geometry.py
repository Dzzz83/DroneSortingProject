"""Conservative attitude-aware assembly sweeps for the isolated sensing study.

All input/output poses use ROS warehouse metres and body FLU quaternions. Known
body solids are geometry, never free-space evidence. This module issues no intent.
"""
from dataclasses import dataclass
import itertools
import math

import numpy as np

from drone_sorting.mapping.observations import rotate, vector


def _finite_vector(values, length):
    result = tuple(float(value) for value in values)
    if len(result) != length or not all(math.isfinite(value) for value in result):
        raise ValueError('Invalid study geometry vector')
    return result


def _quaternion(values):
    result = _finite_vector(values, 4)
    if abs(np.linalg.norm(result)-1) > .001:
        raise ValueError('Study pose quaternion must be normalized')
    return np.asarray(result)/np.linalg.norm(result)


@dataclass(frozen=True)
class BodyBox:
    name: str
    corners: np.ndarray


class AssemblyShape:
    def __init__(self, boxes, loaded):
        if not boxes or type(loaded) is not bool:
            raise ValueError('Missing assembly shape/attachment state')
        self.boxes = tuple(boxes)
        self.loaded = loaded
        self.radius = max(float(np.linalg.norm(box.corners, axis=1).max()) for box in boxes)

    @classmethod
    def from_capture(cls, record, session, reset_sequence, loaded):
        if (record['session'] != session or record['reset_sequence'] != reset_sequence
                or record['loaded'] != loaded):
            raise ValueError('Assembly identity or attachment mismatch')
        parts = record['components']
        if not isinstance(parts, list) or not 1 <= len(parts) <= 512:
            raise ValueError('Invalid assembly components')
        boxes = []
        for part in parts:
            low = _finite_vector(vector(part['minimum_unity_body']), 3)
            high = _finite_vector(vector(part['maximum_unity_body']), 3)
            if any(a >= b for a, b in zip(low, high)):
                raise ValueError('Invalid physical component bounds')
            unity = np.asarray(list(itertools.product(*zip(low, high))))
            # Unity root-local -> ROS body FLU: forward=-z, left=x, up=y.
            corners = np.column_stack((-unity[:, 2], unity[:, 0], unity[:, 1]))
            boxes.append(BodyBox(part['name'], corners))
        shape = cls(boxes, loaded)
        if not math.isfinite(record['enclosing_radius_m']) or abs(shape.radius-record['enclosing_radius_m']) > .002:
            raise ValueError('Assembly radius does not enclose its components')
        if loaded and not any(part['payload'] for part in parts):
            raise ValueError('Loaded assembly omits physical payload')
        return shape

    def interior_cells(self, cells, position, rotation, resolution):
        """Return cells wholly inside one current box, never future swept space.

        This is geometric containment only. The caller still needs a validated
        current reservation and must check occupied evidence independently.
        """
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('Invalid cell resolution')
        origin = np.asarray(_finite_vector(position, 3))
        axes = rotate(np.eye(3), _quaternion(rotation))
        if not cells:
            return set()
        indices = np.asarray(list(cells))
        centers = ((indices + .5) * resolution - origin) @ axes.T
        # Project a world cell onto each body axis to bound all eight corners.
        half = resolution * .5 * np.abs(axes).sum(axis=1)
        inside = np.zeros(len(indices), dtype=bool)
        for box in self.boxes:
            low = box.corners.min(axis=0)
            high = box.corners.max(axis=0)
            inside |= np.all((centers - half >= low) & (centers + half <= high), axis=1)
        return {tuple(int(value) for value in row) for row in indices[inside]}

    def fits_bay(self, start_position, end_position, margin, bay):
        # The continuous geometric bound covers only the required swept solid.
        # It does not label partially overlapping voxels outside the bay as free.
        if not math.isfinite(margin) or margin < 0:
            raise ValueError('Invalid continuous containment margin')
        furthest_root = max(np.linalg.norm(np.asarray(_finite_vector(point, 3))-bay.center)
                            for point in (start_position, end_position))
        return bool(furthest_root+self.radius+margin <= bay.radius)

    def swept_cells(self, start_position, start_rotation, end_position, end_rotation,
                    resolution, margin=.25, maximum_angle_degrees=5):
        """Enclose every intermediate linear-position/shortest-SLERP pose.

        Sampled boxes expand by a Lipschitz displacement bound to contain poses
        between samples, plus the caller's declared tracking/geometry margin.
        The caller must separately establish dynamic stopping and tracking bounds.
        """
        start = np.asarray(_finite_vector(start_position, 3))
        end = np.asarray(_finite_vector(end_position, 3))
        first, last = _quaternion(start_rotation), _quaternion(end_rotation)
        if (not math.isfinite(resolution) or resolution <= 0 or not math.isfinite(margin) or margin < 0
                or not math.isfinite(maximum_angle_degrees) or not 0 < maximum_angle_degrees <= 15):
            raise ValueError('Invalid sweep resolution/margin/angle')
        dot = float(np.dot(first, last))
        if dot < 0:
            last, dot = -last, -dot
        half_angle = math.acos(min(1., max(0., dot)))
        angle = 2*half_angle
        distance = float(np.linalg.norm(end-start))
        steps = max(1, math.ceil(angle/math.radians(maximum_angle_degrees)), math.ceil(distance/(resolution*.5)))
        if steps > 720:
            raise ValueError('Study sweep exceeds bounded calculation region')
        padding = margin+distance/(2*steps)+2*self.radius*math.sin(angle/(4*steps))
        cells = set()
        for index in range(steps+1):
            fraction = index/steps
            if half_angle < 1e-8:
                rotation = first
            else:
                rotation = (math.sin((1-fraction)*half_angle)*first + math.sin(fraction*half_angle)*last)/math.sin(half_angle)
            position = start+fraction*(end-start)
            for box in self.boxes:
                points = rotate(box.corners, rotation)+position
                minimum = np.floor((points.min(axis=0)-padding)/resolution-1e-8).astype(int)
                maximum = np.floor((points.max(axis=0)+padding)/resolution+1e-8).astype(int)
                if math.prod(int(b-a+1) for a, b in zip(minimum, maximum)) > 500000:
                    raise ValueError('Study component sweep exceeds bounded cell count')
                candidates = np.array(list(itertools.product(*(range(int(a), int(b)+1) for a, b in zip(minimum, maximum)))))
                # A world AABB alone fills irrelevant corners around a rotated
                # long body. SAT projection tests retain a conservative rounded
                # box/cell intersection, including the between-sample padding.
                axes = rotate(np.eye(3), rotation)
                low, high = box.corners.min(axis=0), box.corners.max(axis=0)
                center = rotate([(low+high)/2], rotation)[0]+position
                half = (high-low)/2
                relative = (candidates+.5)*resolution-center
                directions = [*np.eye(3), *axes]
                directions += [np.cross(world_axis, body_axis) for world_axis in np.eye(3) for body_axis in axes]
                selected = np.ones(len(candidates), dtype=bool)
                for axis in directions:
                    norm = np.linalg.norm(axis)
                    if norm < 1e-9:
                        continue
                    bound = np.dot(np.abs(axes @ axis), half)+resolution/2*np.abs(axis).sum()+padding*norm
                    selected &= np.abs(relative @ axis) <= bound+1e-8
                cells.update(tuple(int(component) for component in cell) for cell in candidates[selected])
                if len(cells) > 1000000:
                    raise ValueError('Study sweep exceeds bounded cell count')
        return cells


@dataclass(frozen=True)
class StartupBay:
    center: tuple
    radius: float

    @classmethod
    def from_capture(cls, record, session, reset_sequence, configuration, now):
        if (record.get('schema_version') != 1 or record.get('source') != 'fixture_collider_survey'
                or record.get('static_world') is not True or record.get('session') != session
                or record.get('reset_sequence') != reset_sequence or record.get('configuration') != configuration
                or not math.isfinite(record['acquired_utc_s']) or not math.isfinite(now)
                or record['acquired_utc_s'] > now):
            raise ValueError('Invalid surveyed startup bay identity/provenance')
        radius = float(record['radius_m'])
        if not math.isfinite(radius) or not 0 < radius <= 25:
            raise ValueError('Invalid surveyed startup bay radius')
        return cls(_finite_vector(vector(record['center_ros']), 3), radius)

    def contains_cell(self, cell, resolution):
        low, high = np.asarray(cell)*resolution, (np.asarray(cell)+1)*resolution
        farthest = np.maximum(np.abs(low-self.center), np.abs(high-self.center))
        return float(np.linalg.norm(farthest)) <= self.radius


def check_sweep(cells, evidence, resolution, bay=None):
    occupied, unknown = [], []
    for cell in sorted(cells):
        state = evidence.get(cell)
        if state == 'occupied':
            occupied.append(cell)
        elif state != 'free' and not (bay is not None and bay.contains_cell(cell, resolution)):
            unknown.append(cell)
    return dict(clear=not occupied and not unknown, cells=len(cells),
                occupied=len(occupied), unknown=len(unknown),
                occupied_samples=occupied[:5], unknown_samples=unknown[:5])
