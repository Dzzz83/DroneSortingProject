"""Boundary checks for offline aircraft cylinder screening."""
import itertools
import math
import unittest

import numpy as np

from drone_sorting.mapping.study_geometry import AssemblyShape, BodyBox
from study_cylinder import Cylinder, compare, measured_cylinder


class CylinderTests(unittest.TestCase):
    def test_edge_partial_cell_is_never_reserved_and_tangent_blocks(self):
        cylinder = Cylinder(1., -.5, .5)
        root = np.zeros(3)
        cells = cylinder.sweep(root, root, .25, 0)
        self.assertIn((4, 0, 0), cells)
        self.assertIn((3, 1, 0), cells)
        self.assertNotIn((3, 3, 0), cells)
        inside = cylinder.inside(cells, root, (0, 0, 0, 1), .25)
        self.assertNotIn((3, 1, 0), inside)  # Centre fits but the far corner does not.
        self.assertIn((2, 1, 0), inside)
        self.assertNotIn((0, 0, 2), inside)

    def test_rotated_axis_and_translation(self):
        cylinder = Cylinder(1., -.5, .5)
        rotation = (0, math.sqrt(.5), 0, math.sqrt(.5))
        cells = {(6, 0, 0), (4, 0, 2)}
        self.assertEqual(cylinder.inside(cells, np.array([1, 0, 0]), rotation, .25), {(4, 0, 2)})
        sweep = cylinder.sweep(np.zeros(3), np.array([4., 0, 0]), .25, .25)
        self.assertIn((8, 5, 0), sweep)
        self.assertNotIn((8, 5, 3), sweep)

    def test_comparison_preserves_internal_occupied_and_sweeps_gripper(self):
        def box(name, half):
            return BodyBox(name, np.array(list(itertools.product((-half, half), repeat=3))))

        shape = AssemblyShape([box('aircraft', .5), box('gripper', 1.)], False)
        part = dict(name='Physics rotor swept region', minimum=dict(x=-.5, y=-.5, z=-.5),
                    maximum=dict(x=.5, y=.5, z=.5), corner=dict(x=.5, y=.5, z=.5))
        survey = dict(configuration_sha256='abc', aircraft=[part]*4, radius=math.sqrt(.5),
                      gripper=dict(minimum=dict(x=-1, y=-1, z=-1), maximum=dict(x=1, y=1, z=1)),
                      conflicts=[])
        with self.assertRaises(ValueError):
            measured_cylinder(survey, shape, 'mismatch')
        with self.assertRaises(ValueError):
            measured_cylinder(dict(survey, radius=.5), shape, 'abc')
        record = dict(root=dict(x=0, y=0, z=0), body_rotation=dict(x=0, y=0, z=0, w=1))
        evidence = {(0, 0, 0): 'occupied', (6, 0, 0): 'occupied'}
        queries = compare(survey, shape, record, evidence, .25, 'abc')['queries']
        self.assertEqual(queries['yaw_0']['cylinder']['occupied'], 1)
        self.assertEqual(queries['yaw_45']['cylinder']['occupied'], 2)
        self.assertEqual(len(evidence), 2)
