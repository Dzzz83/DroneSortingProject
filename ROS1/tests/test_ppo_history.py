"""The transformer planner in the worker: its clock, its memory, and its shipped networks."""
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from drone_sorting.control.planning_worker import PlanningEngine
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.occupancy import EvidenceGrid, GridSettings
from drone_sorting.mapping.ppo_history import ACTIONS, CONTEXT, VECTOR, HistoryPlanner, Policy, picture, unpack
from drone_sorting.mapping.ppo_policy import VALIDATED_ENVELOPE

ENVELOPE = VehicleEnvelope(**VALIDATED_ENVELOPE)
MODEL = str(Path(__file__).parents[1] / 'package/models/ppo_history')
GOAL = (0., 90., 2.8)


def yard():
    """Open 12 m window with a truck 4.5 m ahead (+Y), driving at the drone at 1.5 m/s."""
    states, indices = np.ones((48, 48, 24), np.uint8), np.zeros((48, 48, 24), np.uint16)
    states[20:28, 42:46], indices[20:28, 42:46] = 2, 2
    return EvidenceGrid(tuple((o, o + n - 1) for o, n in zip((-24, -24, -1), states.shape)), states, 0., indices,
                        np.array([(0., 0., 0.), (0., 0., 0.), (0., -1.5, 0.)], np.float32), np.array([True, False, True]))


class HistoryTests(unittest.TestCase):
    def setUp(self):
        self.engine = PlanningEngine('ppo', dict(model=MODEL, contract='history_v1', decision_s=.1, segment_m=.25,
                                                 goal_radius_m=1., stall_s=30.), 1.4, 4000)
        self.map = SimpleNamespace(current=yard(), settings=GridSettings(), stamp=1000., session='s', reset_sequence=0,
                                   loaded=True, boxes=())

    def call(self, time, generation=0, goal=GOAL):
        return self.engine(SimpleNamespace(
            local_map=self.map, envelope=ENVELOPE, reactive_generation=generation, paused=False, anchor=(0., 0., 2.8),
            goal=goal, target=goal, physical=(0., 0., 2.8), plan_time=time, requested_time=1000.15, observed_time=0.))

    def test_snapshot_age_comes_from_the_ros_clock(self):
        """Unity's simulation time and ROS time differ, so the planner cannot work the age out itself."""
        self.assertIn(self.call(3.).result.state, ('READY', 'HOLD'))
        self.assertIsInstance(self.engine.planner, HistoryPlanner)
        self.assertAlmostEqual(self.engine.planner.evidence_age, .15)

    def test_memory_survives_stops_but_not_a_new_trip(self):
        for k in range(8):
            self.call(3. + .1 * k, generation=k // 3)  # the worker's generation changes after waits and stops
        planner = self.engine.planner
        self.assertEqual((planner.decisions, len(planner.policy.tokens)), (8, 4))
        self.call(3.8, goal=(5., 80., 2.8))
        self.assertIs(self.engine.planner, planner)
        self.assertEqual((planner.decisions, len(planner.policy.tokens)), (1, 1))

    def test_a_turn_is_at_most_twelve_degrees(self):
        self.call(3.)
        heading = self.engine.planner.heading
        for k in range(1, 12):
            self.call(3. + .1 * k)
            self.assertLessEqual(abs(math.remainder(self.engine.planner.heading - heading, 2 * math.pi)), math.radians(12.) + 1e-9)
            heading = self.engine.planner.heading

    def test_speeds_it_never_trained_at_are_refused(self):
        for speed in (.4, 1.1):
            self.engine.speed, self.engine.planner = speed, None
            with self.assertRaisesRegex(ValueError, 'trained for'):
                self.call(3.)

    def test_picture_carries_the_truck_and_its_velocity(self):
        image = unpack(*picture(yard(), 2.8, ENVELOPE))
        truck = np.zeros((48, 48), bool)
        truck[42:46, 20:28] = True
        np.testing.assert_array_equal(image[0] > 0, truck)
        np.testing.assert_allclose(image[3], truck * -.6, atol=1e-6)
        self.assertFalse(image[2].any())

    def test_shipped_networks_give_the_training_machines_scores(self):
        """Recorded with onnxruntime 1.23 on Windows; the ROS image has 1.9."""
        saved, policy = np.load(str(Path(__file__).parent / 'fixtures/history_steps.npz')), Policy(MODEL)
        self.assertGreater(len(saved['scores']), CONTEXT)
        self.assertEqual(saved['vector'].shape[1], VECTOR)
        for k, expected in enumerate(saved['scores']):
            got = policy(dict(vector=saved['vector'][k], masks=saved['masks'][k], velocities=saved['velocities'][k]))
            np.testing.assert_allclose(got, expected, atol=1e-3, err_msg='step %d' % k)
        self.assertEqual(len(got), len(ACTIONS))


if __name__ == '__main__':
    unittest.main()
