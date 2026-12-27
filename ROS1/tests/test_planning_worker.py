"""Worker bounds, failure propagation, shutdown and Python-thread contention."""
import threading
import time
import unittest
from unittest.mock import Mock

from drone_sorting.control.planning_worker import PlanningWorker


class PlanningWorkerTests(unittest.TestCase):
    def test_latest_pending_request_replaces_older_work(self):
        entered, release, finished, wake = (threading.Event() for _ in range(4))
        calls = []
        def compute(request):
            calls.append(request)
            if request == 1:
                entered.set()
                release.wait(2.)
            if request == 3:
                finished.set()
            return request
        worker = PlanningWorker(compute, wake)
        self.addCleanup(worker.close)
        worker.submit(1)
        try:
            self.assertTrue(entered.wait(1.))
            worker.submit(2)
            worker.submit(3)
        finally:
            release.set()
        self.assertTrue(finished.wait(1.))
        worker.close()
        self.assertEqual(calls, [1, 3])
        worker.submit(4)
        self.assertEqual(calls, [1, 3])
        self.assertIsNone(worker.pending)

    def test_failure_is_a_failed_completion_and_wakes_owner(self):
        wake = threading.Event()
        worker = PlanningWorker(Mock(side_effect=RuntimeError('fixture failure')), wake)
        self.addCleanup(worker.close)
        worker.submit('request')
        self.assertTrue(wake.wait(1.))
        completion, = worker.take()
        self.assertEqual(completion.request, 'request')
        self.assertEqual(completion.result.state, 'FAILED')
        self.assertIn('fixture failure', completion.result.reason)
        self.assertFalse(worker.take())

    def test_observation_failure_wakes_owner_without_killing_worker(self):
        wake = threading.Event()
        engine = Mock(side_effect=lambda request: request)
        engine.observe.side_effect = RuntimeError('observation fixture')
        worker = PlanningWorker(engine, wake)
        self.addCleanup(worker.close)
        worker.submit(1)
        self.assertTrue(wake.wait(1.))
        self.assertEqual(worker.take(), [1])
        wake.clear()
        worker.observe(('epoch', 'assembly', 4, None, None, 0., False))
        self.assertTrue(wake.wait(1.))
        self.assertEqual(worker.take_observation_error(),
                         (('epoch', 'assembly', 4), 'observation fixture'))
        self.assertIsNone(worker.take_observation_error())
        self.assertTrue(worker.thread.is_alive())

    def test_shutdown_does_not_wait_for_blocked_planning_or_deliver_late_result(self):
        entered, release, wake = (threading.Event() for _ in range(3))
        def compute(request):
            entered.set()
            release.wait(2.)
            return request
        worker = PlanningWorker(compute, wake)
        worker.submit(1)
        try:
            self.assertTrue(entered.wait(1.))
            started = time.monotonic()
            worker.close(timeout=.01)
            self.assertLess(time.monotonic() - started, .2)
            self.assertTrue(worker.thread.is_alive())
        finally:
            release.set()
            worker.close()
        self.assertFalse(worker.thread.is_alive())
        self.assertFalse(worker.take())
        self.assertFalse(wake.is_set())


class PlanningEngineTests(unittest.TestCase):
    def test_heuristic_observation_target_does_not_change_with_float32_altitude(self):
        from copy import copy
        from drone_sorting.control.planning_worker import PlanningEngine, PlanningRequest
        from drone_sorting.mapping.local_planner import VehicleEnvelope
        from drone_sorting.mapping.occupancy import OccupancyMap
        from test_occupancy import snapshot
        grid = OccupancyMap()
        grid.ingest(snapshot(), 100.)
        altitude = 2.799999952316284
        target = (4., 5., 2.8)
        anchor = (4., 4., altitude)
        goal = (4., 5., altitude)
        settings = dict(step_m=.25, opening_m=.5, divergence_m=2.5, recovery_s=30., maximum_recoveries=4)
        engine = PlanningEngine('heuristic', settings, .6, 4000)
        identity = (('test', 0), (grid.loaded, grid.boxes), target)
        request = PlanningRequest(1, identity, anchor, goal, target, anchor, 100., 100., 50., copy(grid),
                                  VehicleEnvelope(.35, .35, .35, .35), 0, False)
        engine(request)
        engine.planner.recoveries = 2
        engine.planner.side = -1
        engine.observe((identity[0], identity[1], 0, anchor, target, 50.02, False))
        self.assertEqual(engine.planner.destination, target)
        self.assertEqual(engine.planner.recoveries, 2)
        self.assertEqual(engine.planner.side, -1)

    def test_ppo_visual_state_is_surfaced_only_when_enabled(self):
        from copy import copy
        from unittest.mock import patch
        from drone_sorting.control.planning_worker import PlanningEngine, PlanningRequest
        from drone_sorting.mapping.local_planner import VehicleEnvelope
        from drone_sorting.mapping.occupancy import OccupancyMap
        from test_occupancy import snapshot
        grid = OccupancyMap()
        grid.ingest(snapshot(), 100.)
        anchor, target = (4., 4., 3.), (8., 4., 3.)
        settings = dict(model='unused', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30., contract='traffic_v1')
        identity = (('test', 0), (grid.loaded, grid.boxes), target)
        request = PlanningRequest(1, identity, anchor, target, target, anchor, 100., 100., 50., copy(grid),
                                  VehicleEnvelope(.35, .35, .35, .35), 0, False)

        class StubPolicy:
            def __call__(self, values):
                return 0.

            def predict_distribution(self, values):
                return .25, .75, -.4

        with patch('drone_sorting.mapping.ppo_traffic.OnnxPolicy', return_value=StubPolicy()):
            disabled = PlanningEngine('ppo', settings, .6, 4000, ppo_visual=False)(request)
            self.assertIsNone(disabled.ppo_visual)
            enabled = PlanningEngine('ppo', settings, .6, 4000, ppo_visual=True)(request)
            self.assertIsNotNone(enabled.ppo_visual)
            self.assertAlmostEqual(sum(enabled.ppo_visual['slice_probs']), 1., places=12)
            # Detached copy: mutating completion does not mutate planner state.
            enabled.ppo_visual['slice_probs'][0] = 99.
            self.assertNotEqual(enabled.planner.last_visual['slice_probs'][0], 99.)
