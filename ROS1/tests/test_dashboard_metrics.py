"""Validate measured motion, run correlation, stale feedback and bounded history."""
import json
import math
from pathlib import Path
import unittest

from drone_sorting.dashboard.metrics import FlightMetrics
from drone_sorting.dashboard.telemetry import Telemetry, load_course
from drone_sorting.interfaces.run_observation import RunObservation

ROOT = Path(__file__).resolve().parents[2]


def sample(sequence=0, elapsed=0., position=(34.,50.,3.), session="session", reset=0):
    return Telemetry(session,reset,sequence,100.+elapsed,elapsed,elapsed,tuple(position),
                     (0.,0.,0.,1.),"two_warehouse","revision")


class DashboardMetricsTests(unittest.TestCase):
    def setUp(self):
        self.now=0.
        self.metrics=FlightMetrics({},clock=lambda:self.now,utc_clock=lambda:100.+self.now)

    def test_inspection_expiry_session_reset_and_last_hold(self):
        self.metrics.accept(sample())
        data = dict(session='session', reset_sequence=0, stamp=100.)
        with self.assertRaises(ValueError):
            self.metrics.accept_inspection(dict(data, ppo=dict(clearance_m=[0.])))
        self.metrics.accept_inspection(dict(data, ppo=dict(clearance_m=[1.25] * 16)))
        self.assertEqual(self.metrics.snapshot()['ppo_forward_m'], 1.25)
        self.metrics.accept_inspection(dict(data, session='other'))
        self.metrics.accept_inspection(dict(data, reset_sequence=1))
        self.metrics.accept_diagnostic(dict(data, reason='fresh_stopping_sweep_blocked',
                                            state='NAVIGATING'))
        self.metrics.accept_diagnostic(dict(data, reason='MOVING', state='NAVIGATING',
                                            planning_metrics=dict(total_seconds=.25), speed_ceiling=.6))
        self.assertEqual(self.metrics.snapshot()['diagnostic']['planning_total_s'], .25)
        current = self.metrics.latest_inspection()
        self.assertEqual(current['last_hold']['reason'], 'fresh_stopping_sweep_blocked')
        self.assertEqual((current['session'], current['reset_sequence']), ('session', 0))
        self.now = 1.6
        self.assertIsNone(self.metrics.latest_inspection())
        self.assertIsNone(self.metrics.snapshot()['ppo_forward_m'])
        self.metrics.accept_inspection(dict(data, stamp=101.6))
        self.metrics.accept(sample(1, 1.6, reset=1))
        self.assertIsNone(self.metrics.latest_inspection())
        self.metrics.accept_inspection(dict(data, reset_sequence=1, stamp=101.6))
        self.assertIsNone(self.metrics.latest_inspection()['last_hold'])

    def test_known_three_dimensional_distance_and_speed(self):
        self.metrics.accept(sample())
        self.now=.5
        self.metrics.accept(sample(1,.5,(34.3,50.,3.4)))
        result=self.metrics.snapshot()
        self.assertAlmostEqual(result["distance_m"],.5)
        self.assertAlmostEqual(result["speed_mps"],1.)
        self.assertAlmostEqual(result["heading_deg"],90.)
        self.assertAlmostEqual(result["vertical_speed_mps"],.8)

    def test_optional_planner_stats_are_recorded_and_legacy_status_still_works(self):
        self.metrics.accept(sample())
        payload = dict(stamp=100., reset_sequence=0, state='NAVIGATING', reason='MOVING')
        self.metrics.accept_diagnostic(payload)
        self.assertNotIn('planner_stats', self.metrics.snapshot()['diagnostic'])
        stats = dict(expanded=4, changed_edges=2, synchronization_seconds=.01,
                     repair_seconds=.02, reset_reason=None)
        self.metrics.accept_diagnostic(dict(payload, planner_stats=stats))
        self.assertEqual(self.metrics.snapshot()['diagnostic']['planner_stats'], stats)
        for invalid in (dict(stats, expanded=-1), dict(stats, repair_seconds=float('nan')),
                        dict(stats, changed_edges=True)):
            with self.assertRaises(ValueError):
                self.metrics.accept_diagnostic(dict(payload, planner_stats=invalid))
        self.assertEqual(self.metrics.snapshot()['diagnostic']['planner_stats'], stats)

    def test_grid_paths_and_smoothing_are_visible_with_or_without_repair_stats(self):
        self.metrics.accept(sample())
        payload = dict(stamp=100., reset_sequence=0, state='NAVIGATING')
        path = [(1., 2., 3.), (2., 3., 3.), (3., 4., 3.)]
        stats = dict(expanded=4, call=1, raw_path=path, smoothed_path=path[::2],
                     smoothing_seconds=.0001)
        for extra in ({}, dict(changed_edges=2, synchronization_seconds=.01,
                               repair_seconds=.02, reset_reason=None)):
            expected = dict(stats, **extra)
            self.metrics.accept_diagnostic(dict(payload, planner_stats=expected))
            self.assertEqual(self.metrics.snapshot()['diagnostic']['planner_stats'], expected)
        for invalid in (dict(stats, smoothing_seconds=-1), dict(stats, raw_path=[[1., 2.]])):
            with self.assertRaises(ValueError):
                self.metrics.accept_diagnostic(dict(payload, planner_stats=invalid))

    def test_pure_vertical_motion_has_no_horizontal_direction(self):
        self.metrics.accept(sample())
        self.metrics.accept(sample(1,.2,(34.,50.,3.2)))
        self.assertIsNone(self.metrics.snapshot()["heading_deg"])

    def test_monitor_matches_algorithm_and_expires_package_independently(self):
        self.metrics.accept(sample())
        run = RunObservation("navigation", (34, 119.5, 2.8))
        identity = dict(unity_session_id="session", reset_sequence=0)
        run.bind(identity)
        self.metrics.accept_course(dict(identity, stamp_utc_s=100., delivered=False,
                                        package_attached=True, collision_observed=False))
        self.assertTrue(self.metrics.snapshot()["physical"]["package_attached"])
        self.metrics.accept(sample(1, .3, (34, 50.2, 3)))
        self.now = .6
        self.metrics.accept(sample(2, .6, (34, 50.4, 3)))
        self.assertIsNone(self.metrics.snapshot()["physical"])
        self.metrics.accept_workflow(dict(stamp=100.6, algorithm="dstar_lite",
                                          run=run.snapshot("ARRIVED", True, 100.6)))
        self.now = 2.
        result = self.metrics.snapshot()
        self.assertTrue(result["stale"])
        self.assertEqual(result["workflow"]["algorithm"], "dstar_lite")
        self.assertAlmostEqual(result["workflow"]["final_distance_m"], .4)
        self.assertFalse(result["workflow"]["delivery_confirmed"])
        self.metrics.accept(sample(3, 2., reset=1))
        self.assertIsNone(self.metrics.snapshot()["workflow"])

    def test_stale_data_does_not_claim_zero_speed(self):
        self.metrics.accept(sample())
        self.now=.51
        result=self.metrics.snapshot()
        self.assertTrue(result["stale"])
        self.assertEqual(result["motion"],"unavailable")
        self.assertIsNone(result["speed_mps"])

    def test_delayed_source_is_stale_even_when_just_received(self):
        self.now=2.
        self.metrics.accept(sample())
        self.assertTrue(self.metrics.snapshot()["stale"])

    def test_stale_physical_observation_cannot_confirm_delivery(self):
        self.now=2.
        self.metrics.accept(sample(1,2.))
        run=RunObservation("delivery",(34,119.5,3),clock=lambda:2.)
        run.bind(dict(unity_session_id="session",reset_sequence=0))
        self.metrics.accept_workflow(dict(stamp=102.,run=run.snapshot("COMPLETE",True,102.)))
        self.metrics.accept_course(dict(unity_session_id="session",reset_sequence=0,stamp_utc_s=100.,
            delivered=True,package_attached=False,collision_observed=False,contact=""))
        self.assertFalse(self.metrics.snapshot()["workflow"].get("delivery_confirmed",False))

    def test_observed_startup_hold_is_not_mistaken_for_late_collection(self):
        self.metrics.accept(sample())
        run=RunObservation("navigation",(34,51,3),clock=lambda:0.)
        run.bind(dict(unity_session_id="session",reset_sequence=0))
        status=run.snapshot("NAVIGATING",True,100.)
        for index in range(1,11):
            self.now=index*.1
            self.metrics.accept(sample(index,self.now))
            self.metrics.accept_workflow(dict(stamp=100.+self.now,run=status))
        self.assertFalse(self.metrics.snapshot()["distance_partial"])

    def test_gaps_jumps_and_resets_do_not_inflate_distance(self):
        self.metrics.accept(sample())
        self.metrics.accept(sample(1,1.,(35.,50.,3.)))
        self.metrics.accept(sample(2,1.1,(100.,50.,3.)))
        result=self.metrics.snapshot()
        self.assertEqual(result["distance_m"],0.)
        self.assertTrue(result["distance_partial"])
        self.assertEqual(len(result["trail"]),3)
        self.metrics.accept(sample(3,1.2,reset=1))
        self.assertEqual(self.metrics.snapshot()["distance_m"],0.)
        self.assertFalse(self.metrics.accept(sample(4,1.3,reset=0)))

    def test_new_play_at_reset_zero_rejects_retired_session(self):
        self.metrics.accept(sample(reset=5))
        self.assertTrue(self.metrics.accept(sample(session="new")))
        self.assertFalse(self.metrics.accept(sample(10,5.,session="session",reset=6)))
        self.assertEqual(self.metrics.snapshot()["trial"],("new",0))

    def test_duplicate_and_nonprogressing_source_times_are_rejected(self):
        self.metrics.accept(sample(1,.1))
        self.assertFalse(self.metrics.accept(sample(1,.2)))
        self.assertFalse(self.metrics.accept(sample(2,.1)))

    def test_stop_hysteresis_and_distance_independent_of_display(self):
        self.metrics.accept(sample())
        self.metrics.accept(sample(1,.1,(34.,50.1,3.)))
        for index in range(2,25):
            self.metrics.accept(sample(index,index*.1,(34.,50.1,3.)))
        self.assertEqual(self.metrics.snapshot()["motion"],"stationary")
        self.assertAlmostEqual(self.metrics.snapshot()["distance_m"],.1)
        self.assertLess(len(self.metrics.snapshot()["trail"][0]),5)

    def test_milestones_freeze_and_reset_retains_original_run_identity(self):
        clock=[0.]
        observation=RunObservation("delivery",(34,119.5,3),clock=lambda:clock[0])
        observation.bind(dict(unity_session_id="session",reset_sequence=0))
        observation.snapshot("PICKUP",True,100.)
        clock[0]=2.
        observation.snapshot("TRAVEL_TO_DROPOFF",True,102.)
        clock[0]=10.
        observation.snapshot("DROPOFF",True,110.)
        clock[0]=12.
        result=observation.snapshot("COMPLETE",True,112.)
        self.assertEqual(result["navigation_elapsed_wall_s"],8.)
        self.assertEqual(result["elapsed_wall_s"],12.)
        clock[0]=100.
        self.assertEqual(observation.snapshot("COMPLETE",True,200.),result)
        observation.bind(dict(unity_session_id="session",reset_sequence=1))
        self.assertEqual(observation.identity,("session",0))

    def test_wrong_run_status_and_unconfirmed_completion_are_not_success(self):
        self.metrics.accept(sample())
        run=RunObservation("delivery",(34,119.5,3),clock=lambda:0.)
        run.bind(dict(unity_session_id="other",reset_sequence=0))
        self.assertFalse(self.metrics.accept_workflow(dict(stamp=100.,run=run.snapshot("COMPLETE",True,100.))))
        run.bind(dict(unity_session_id="session",reset_sequence=0),allow_reset=True)
        self.assertTrue(self.metrics.accept_workflow(dict(stamp=100.,run=run.snapshot("COMPLETE",True,100.))))
        self.assertFalse(self.metrics.snapshot()["workflow"].get("delivery_confirmed",False))
        self.metrics.accept_course(dict(unity_session_id="session",reset_sequence=0,stamp_utc_s=100.,
            delivered=True,package_attached=False,collision_observed=False,contact=""))
        self.assertTrue(self.metrics.snapshot()["workflow"]["delivery_confirmed"])

    def test_delivery_confirmation_is_recorded_without_a_viewer(self):
        self.metrics.accept(sample())
        run=RunObservation("delivery",(34,119.5,3),clock=lambda:0.)
        run.bind(dict(unity_session_id="session",reset_sequence=0))
        self.metrics.accept_workflow(dict(stamp=100.,run=run.snapshot("COMPLETE",True,100.)))
        self.metrics.accept_course(dict(unity_session_id="session",reset_sequence=0,stamp_utc_s=100.,
            delivered=True,package_attached=False,collision_observed=False,contact=""))
        # The first viewer connects after Unity stopped; confirmation was already observed.
        self.now=2.
        self.assertTrue(self.metrics.snapshot()["workflow"].get("delivery_confirmed",False))

    def test_invalid_workflow_start_does_not_replace_valid_state(self):
        self.metrics.accept(sample())
        run=RunObservation("navigation",(34,51,3),clock=lambda:0.)
        run.bind(dict(unity_session_id="session",reset_sequence=0))
        status=run.snapshot("NAVIGATING",True,100.)
        self.metrics.accept_workflow(dict(stamp=100.,run=status))
        invalid=dict(status,started_stamp_utc_s=float('nan'),stage="FAILED",terminal=True)
        with self.assertRaises(ValueError):
            self.metrics.accept_workflow(dict(stamp=100.,run=invalid))
        result=self.metrics.snapshot()["workflow"]
        self.assertEqual(result["stage"],"NAVIGATING")
        json.dumps(result,allow_nan=False)

    def test_avoidance_metadata_and_delivery_metrics_do_not_require_depth_diagnostics(self):
        for mode in ('depth', 'heuristic', None):
            with self.subTest(mode=mode):
                self.setUp()
                self.metrics.accept(sample())
                run = RunObservation('delivery', (34, 119.5, 3), clock=lambda: self.now,
                                     avoidance_mode=mode)
                run.bind(dict(unity_session_id='session', reset_sequence=0))
                status = run.snapshot('TRAVEL_TO_DROPOFF', True, 100.)
                self.metrics.accept_workflow(dict(stamp=100., run=status))
                invalid = dict(status, avoidance_mode='unknown')
                with self.assertRaises(ValueError):
                    self.metrics.accept_workflow(dict(stamp=100., run=invalid))
                self.now = .2
                self.metrics.accept(sample(1, .2, (34., 50.2, 3.)))
                self.metrics.accept_workflow(dict(stamp=100.2, run=run.snapshot('COMPLETE', True, 100.2)))
                self.metrics.accept_course(dict(unity_session_id='session', reset_sequence=0,
                    stamp_utc_s=100.2, delivered=True, package_attached=False,
                    collision_observed=False, contact=''))
                result = self.metrics.snapshot()
                self.assertEqual(result['workflow']['avoidance_mode'], mode)
                self.assertTrue(result['workflow']['delivery_confirmed'])
                self.assertAlmostEqual(result['workflow']['elapsed_wall_s'], .2)
                self.assertAlmostEqual(result['workflow']['navigation_elapsed_wall_s'], .2)
                self.assertAlmostEqual(result['distance_m'], .2)
                self.assertIsNone(result['diagnostic'])

    def test_motion_is_unknown_until_measured_again_after_a_gap(self):
        self.metrics.accept(sample())
        self.now=.1
        self.metrics.accept(sample(1,.1,(34.,50.1,3.)))
        self.assertEqual(self.metrics.snapshot()["motion"],"moving")
        self.now=1.
        self.metrics.accept(sample(2,1.,(34.,50.1,3.)))
        result=self.metrics.snapshot()
        self.assertEqual(result["motion"],"awaiting_motion")
        self.assertIsNone(result["speed_mps"])

    def test_long_fixture_retains_bounded_trail_and_full_distance(self):
        for index in range(18001):
            self.now=index*.05
            self.metrics.accept(sample(index,self.now,(34.+index*.04,50.,3.)))
        result=self.metrics.snapshot()
        self.assertLessEqual(sum(map(len,result["trail"])),5000)
        self.assertAlmostEqual(result["distance_m"],720.,places=6)
        self.assertLess(len(json.dumps(result)),2*1024*1024)

    def test_telemetry_validation_rejects_bad_fields(self):
        valid=dict(schema_version=1,frame_id="warehouse",unity_session_id="session",reset_sequence=0,
            sample_sequence=0,stamp_utc_s=100.,session_elapsed_s=0.,simulation_time_s=0.,
            position=dict(x=34.,y=50.,z=3.),orientation=dict(x=0.,y=0.,z=0.,w=1.),
            layout_id="two_warehouse",layout_revision="")
        self.assertEqual(Telemetry.decode(json.dumps(valid)).position,(34.,50.,3.))
        for name,value in (("schema_version",True),("reset_sequence",True),("session_elapsed_s",-1),
                           ("position",[0,math.nan,3]),("orientation",[0,0,0,2]),("frame_id","unity")):
            with self.subTest(field=name),self.assertRaises((ValueError,KeyError,TypeError)):
                Telemetry.decode(json.dumps(dict(valid,**{name:value})))

    def test_committed_map_resource_matches_validated_export(self):
        path=ROOT/"ROS1/package/config/course_maps/two_warehouse.json"
        course=load_course(path)
        self.assertEqual(path.read_bytes(),(ROOT/"Unity/Assets/Resources/CourseMap.json").read_bytes())
        self.assertEqual(course["landmarks"][0]["position"],dict(x=34.,y=50.,z=3.))
        lintels=[shape for shape in course["shapes"] if shape["label"]=="Loading lintel"]
        self.assertEqual(len(lintels),2)
        self.assertTrue(all(shape["kind"]=="overhead" for shape in lintels))

    def test_ppo_visual_validation_ordering_resets_wait_and_expiry(self):
        def ppo(session="session", reset=0, stamp=5.0, active=True, reason="MOVING",
                slice_probs=(0.1, 0.2, 0.4, 0.2, 0.1), **extra):
            payload = dict(session=session, reset_sequence=reset, stamp=stamp, active=active,
                           reason=reason, heading_rad=0.25, chosen_turn_deg=3.0,
                           slice_probs=list(slice_probs))
            payload.update(extra)
            return payload

        # Data before a matching trial is ignored and cannot create a trial.
        self.assertIsNone(self.metrics.snapshot()["ppo_visual"])
        self.assertFalse(self.metrics.accept_ppo_visual(ppo()))
        self.assertIsNone(self.metrics.snapshot()["trial"])
        self.assertIsNone(self.metrics.snapshot()["ppo_visual"])

        # Non-UTC ROS stamp (5.0 while utc_clock is 100.0) stays valid and fresh.
        self.metrics.accept(sample())
        self.assertTrue(self.metrics.accept_ppo_visual(ppo(stamp=5.0, move_prob=0.85, wait_prob=0.15)))
        snap = self.metrics.snapshot()["ppo_visual"]
        self.assertIsNotNone(snap)
        self.assertTrue(snap["active"])
        self.assertFalse(snap["wait"])
        self.assertFalse(snap["stale"])
        self.assertEqual(snap["status"], "active")
        self.assertEqual(snap["slice_probs"], [0.1, 0.2, 0.4, 0.2, 0.1])
        self.assertAlmostEqual(snap["move_prob"], 0.85)
        self.assertAlmostEqual(snap["wait_prob"], 0.15)

        # Malformed payloads raise ValueError and preserve the last valid state.
        for bad in (
            ppo(active=1),
            ppo(stamp=float("nan")),
            ppo(stamp=-1.0),
            ppo(reason=""),
            ppo(slice_probs=[0.2, 0.3, 0.5]),
            ppo(slice_probs=[-0.1, 0.3, 0.4, 0.2, 0.2]),
            ppo(slice_probs=[0.0, 0.0, 0.0, 0.0, 0.0]),
            ppo(slice_probs=[0.3, 0.3, 0.3, 0.3, 0.3]),
            ppo(move_prob=0.5),
            ppo(move_prob=0.7, wait_prob=0.7),
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.metrics.accept_ppo_visual(bad)
        self.assertEqual(self.metrics.snapshot()["ppo_visual"]["slice_probs"], [0.1, 0.2, 0.4, 0.2, 0.1])

        # Regressing timestamp, wrong reset, and other session are rejected.
        self.assertFalse(self.metrics.accept_ppo_visual(ppo(stamp=4.9)))
        self.assertFalse(self.metrics.accept_ppo_visual(ppo(reset=1, stamp=6.0)))
        self.assertFalse(self.metrics.accept_ppo_visual(ppo(session="other", stamp=6.0)))

        # Intentional Wait at same timestamp suppresses directional slices while keeping Wait active.
        self.assertTrue(self.metrics.accept_ppo_visual(
            ppo(stamp=5.0, reason="ppo_wait", move_prob=0.2, wait_prob=0.8)))
        wait_snap = self.metrics.snapshot()["ppo_visual"]
        self.assertTrue(wait_snap["active"])
        self.assertTrue(wait_snap["wait"])
        self.assertEqual(wait_snap["status"], "wait")
        self.assertIsNone(wait_snap["slice_probs"])
        self.assertAlmostEqual(wait_snap["wait_prob"], 0.8)

        # Active data expires after 0.5 s monotonic receipt age and recovers on a valid update.
        self.now = 0.6
        self.metrics.accept(sample(1, 0.6))
        expired = self.metrics.snapshot()["ppo_visual"]
        self.assertFalse(expired["active"])
        self.assertFalse(expired["wait"])
        self.assertTrue(expired["stale"])
        self.assertEqual(expired["status"], "delayed")
        self.assertIsNone(expired["slice_probs"])

        self.assertTrue(self.metrics.accept_ppo_visual(ppo(stamp=5.6, reason="MOVING")))
        recovered = self.metrics.snapshot()["ppo_visual"]
        self.assertTrue(recovered["active"])
        self.assertEqual(recovered["status"], "active")
        self.assertEqual(recovered["slice_probs"], [0.1, 0.2, 0.4, 0.2, 0.1])

        # Inactive all-zero payload clears percentages and does NOT become delayed over time.
        self.assertTrue(self.metrics.accept_ppo_visual(
            ppo(stamp=5.6, active=False, reason="awaiting_confirmed_stop", slice_probs=[0.0] * 5)))
        for step in (1.0, 2.0, 3.0):
            self.now = step
            self.metrics.accept(sample(int(step * 10), step))
        inactive = self.metrics.snapshot()["ppo_visual"]
        self.assertFalse(inactive["active"])
        self.assertFalse(inactive["stale"])
        self.assertEqual(inactive["status"], "inactive")
        self.assertIsNone(inactive["slice_probs"])

        # Live telemetry staleness forces PPO visual stale too.
        self.assertTrue(self.metrics.accept_ppo_visual(ppo(stamp=6.0)))
        self.now = 3.6
        stale_telemetry = self.metrics.snapshot()
        self.assertTrue(stale_telemetry["stale"])
        self.assertTrue(stale_telemetry["ppo_visual"]["stale"])
        self.assertFalse(stale_telemetry["ppo_visual"]["active"])
        self.assertIsNone(stale_telemetry["ppo_visual"]["slice_probs"])

        # Reset and retired session handling.
        self.metrics.accept(sample(31, 3.6, reset=1))
        self.assertIsNone(self.metrics.snapshot()["ppo_visual"])
        self.assertFalse(self.metrics.accept_ppo_visual(ppo(reset=0, stamp=7.0)))
        self.assertTrue(self.metrics.accept_ppo_visual(ppo(reset=1, stamp=0.0)))
        self.metrics.accept(sample(0, 3.7, session="new", reset=0))
        self.assertIsNone(self.metrics.snapshot()["ppo_visual"])
        self.assertFalse(self.metrics.accept_ppo_visual(ppo(session="session", reset=1, stamp=8.0)))
