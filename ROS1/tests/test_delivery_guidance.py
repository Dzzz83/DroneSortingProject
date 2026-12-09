"""Delivery stages reuse camera pickup and require real, correctly timed acknowledgements."""

import unittest

from drone_sorting.mission.delivery_guidance import DeliveryGuidance, DeliverySettings, ObservationAccessSettings


class DeliveryGuidanceTests(unittest.TestCase):
    def test_pickup_only_waits_for_confirmation_then_lifts_and_keeps_holding(self):
        node = DeliveryGuidance(stop_after_pickup=True)
        node.pickup.center = (32.8, 24, 0.3)
        node.pickup.transition("WAIT_FOR_PICKUP", 100)
        position = (32.8, 24, 1.25)
        self.assertEqual(node.update_command(position, 101)["phase"], "WAIT_FOR_PICKUP")
        node.acknowledge("DROP_DONE", 101)
        self.assertEqual(node.phase, "WAIT_FOR_PICKUP")
        node.acknowledge("PICKUP_DONE", 102)
        lifting = node.update_command(position, 103)
        self.assertEqual(lifting["phase"], "LIFT")
        self.assertGreater(lifting["speed"], 0)

        position = (32.8, 24, 2.25)
        for now in (104, 105, 1000):
            with self.subTest(now=now):
                self.assertEqual(node.update_command(position, now), {
                    "target": position, "speed": 0.0, "action": "",
                    "phase": "VERIFIED", "reason": None,
                    "movement": "HOLD", "requires_package": False,
                })
                self.assertNotEqual(node.stage, "TRAVEL_TO_DROPOFF")

    def lifted(self):
        node = DeliveryGuidance()
        node.pickup.center = (32.8, 24, 0.3)
        node.pickup.transition("LIFT", 100)
        command = node.update_command((32.8, 24, 2.25), 101)
        self.assertEqual(command["phase"], "CARRY_ASCEND")
        self.assertEqual(command["speed"], 0)
        return node

    def at_release(self):
        node = self.lifted()
        self.assertEqual(node.update_command((32.8, 24, 6), 102)["phase"], "CARRY")
        self.assertEqual(node.update_command((12, 55, 6), 103)["phase"], "LOWER")
        return node

    def test_vertical_clearance_precedes_lateral_carry_and_lowering(self):
        node = self.lifted()
        command = node.update_command((32.8, 24, 3), 101.1)
        self.assertEqual(command["target"], (32.8, 24, 6))
        node.update_command((32.8, 24, 6), 102)
        self.assertEqual(node.update_command((32.8, 24, 6), 102.1)["target"], (12, 55, 6))
        node.update_command((12, 55, 6), 103)
        command = node.update_command((12, 55, 5), 103.1)
        self.assertEqual(command["target"], (12, 55, 1.4))
        self.assertEqual(command["speed"], 0.2)
        self.assertEqual(command["action"], "")

    def test_release_once_then_wait_for_drop_acknowledgement_and_settling(self):
        node = self.at_release()
        command = node.update_command((12, 55, 1.4), 104)
        self.assertEqual(command["action"], "DROP")
        self.assertEqual(command["speed"], 0)
        for now in (104.1, 104.2):
            self.assertEqual(node.update_command((12, 55, 1.4), now)["action"], "")
        node.acknowledge("PICKUP_DONE", 104.3)
        self.assertEqual(node.phase, "WAIT_FOR_DROP")
        node.acknowledge("DROP_DONE", 104.4)
        self.assertEqual(node.update_command((12, 55, 1.4), 105)["phase"], "SETTLE")
        self.assertEqual(node.update_command((12, 55, 1.4), 106.5)["phase"], "COMPLETE")
        node.acknowledge("DROP_DONE", 107)
        self.assertEqual(node.update_command((12, 55, 1.4), 107)["speed"], 0)

    def test_premature_drop_acknowledgement_cannot_skip_carry(self):
        node = self.lifted()
        node.acknowledge("DROP_DONE", 101.1)
        self.assertEqual(node.phase, "CARRY_ASCEND")
        node = self.at_release()
        node.acknowledge("DROP_DONE", 103.1)
        self.assertEqual(node.phase, "LOWER")

    def test_missing_acknowledgement_and_stalled_travel_fail_while_holding(self):
        node = self.at_release()
        node.update_command((12, 55, 1.4), 104)
        command = node.update_command((12, 55, 1.4), 110)
        self.assertEqual(command["reason"], "drop_timeout")
        self.assertEqual(command["speed"], 0)
        node = self.lifted()
        command = node.update_command((32.8, 24, 3), 222)
        self.assertEqual(command["reason"], "delivery_timeout")
        self.assertEqual(command["speed"], 0)

    def test_timeouts_allow_the_deadline_but_fail_after_it(self):
        node = self.at_release()
        position = (12, 55, 1.4)
        node.update_command(position, 104)
        waiting = node.update_command(position, 109)
        self.assertEqual(waiting["phase"], "WAIT_FOR_DROP")
        self.assertEqual(waiting["speed"], 0)
        self.assertEqual(waiting["action"], "")
        self.assertEqual(node.update_command(position, 109.01)["reason"], "drop_timeout")

        node = self.lifted()
        moving = node.update_command((32.8, 24, 3), 221)
        self.assertEqual(moving["phase"], "CARRY_ASCEND")
        self.assertGreater(moving["speed"], 0)
        self.assertEqual(node.update_command((32.8, 24, 3), 221.01)["reason"], "delivery_timeout")

    def test_failed_pickup_remains_stopped_without_starting_delivery(self):
        node = DeliveryGuidance()
        node.pickup.transition("WAIT_FOR_PICKUP", 100)
        position = (34, 25, 1.4)
        failure = node.update_command(position, 106)
        self.assertEqual(failure["phase"], "FAILED")
        self.assertEqual(failure["reason"], "phase_timeout")
        node.acknowledge("PICKUP_DONE", 107)
        stopped = node.update_command(position, 108)
        self.assertEqual(stopped, failure)
        self.assertEqual(stopped["target"], position)
        self.assertEqual(stopped["speed"], 0)
        self.assertEqual(stopped["action"], "")
        self.assertNotEqual(node.stage, "TRAVEL_TO_DROPOFF")

    def test_perception_after_pickup_cannot_move_the_locked_center(self):
        node = self.lifted()
        node.observe({"state": "DETECTIONS", "frame_id": "warehouse", "stamp": {"secs": 102, "nsecs": 0},
                      "candidates": [{"position": [33, 24, 0.3], "grasp": {"ready": True, "center": [33, 24, 0.3]}}]}, 102)
        self.assertEqual(node.center, (32.8, 24, 0.3))

    def test_invalid_settings_are_rejected_but_negative_horizontal_coordinates_are_allowed(self):
        for values in ({"carry_height": 1}, {"drop_timeout": 0}, {"dropoff_x": float("nan")}, {"carry_speed": -1}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                DeliverySettings(**values)
        self.assertEqual(DeliverySettings(dropoff_x=-1).dropoff_x, -1)


class ObservationAccessTests(unittest.TestCase):
    def test_access_requires_settings_but_pickup_can_start_without_access(self):
        node = DeliveryGuidance()
        self.assertEqual(node.update_command((34, 25, 6), 100)["phase"], "OBSERVE")
        self.assertEqual(node.stage, "PICKUP")

    def test_ascent_travel_hover_and_only_post_arrival_observations(self):
        node = DeliveryGuidance(access_settings=ObservationAccessSettings())
        payload = {"state": "DETECTIONS", "frame_id": "warehouse", "stamp": {"secs": 100, "nsecs": 0},
                   "candidates": [{"grasp": {"ready": True, "center": [32.8, 24, 0.3]}}]}
        node.observe(payload, 100)
        self.assertIsNone(node.center)
        self.assertEqual(node.update_command((34, 10, 2), 100)["target"], (34, 10, 6))
        self.assertEqual(node.update_command((34, 10, 6), 108)["phase"], "GO_TO_OBSERVATION")
        self.assertEqual(node.update_command((34, 10, 6), 109)["target"], (34, 25, 6))
        self.assertEqual(node.update_command((34, 25, 6), 138)["phase"], "HOVER")
        self.assertEqual(node.update_command((34, 25, 6), 138.5)["phase"], "HOVER")
        self.assertEqual(node.update_command((34, 25, 6), 139)["phase"], "OBSERVE")
        payload["stamp"]["secs"] = 138
        node.observe(payload, 139)
        self.assertIsNone(node.center)
        for stamp in (139, 139.2, 139.4):
            payload["stamp"] = {"secs": int(stamp), "nsecs": round((stamp % 1) * 1e9)}
            node.observe(payload, stamp)
        self.assertEqual(node.update_command((34, 25, 6), 139.4)["phase"], "APPROACH")

    def test_hover_drift_resets_settling_and_access_timeout_holds(self):
        node = DeliveryGuidance(access_settings=ObservationAccessSettings())
        node.update_command((34, 10, 2), 100)
        node.update_command((34, 10, 6), 108)
        node.update_command((34, 25, 6), 138)
        self.assertGreater(node.update_command((34.1, 25, 6), 138.8)["speed"], 0)
        self.assertEqual(node.update_command((34, 25, 6), 139)["phase"], "HOVER")
        self.assertEqual(node.update_command((34, 25, 6), 140)["phase"], "OBSERVE")
        node = DeliveryGuidance(access_settings=ObservationAccessSettings())
        node.update_command((34, 10, 2), 100)
        node.acknowledge("PICKUP_DONE", 101)
        node.acknowledge("DROP_DONE", 101)
        result = node.update_command((34, 10, 2), 161)
        self.assertEqual(result["reason"], "observation_access_timeout")
        self.assertEqual(result["speed"], 0)
        self.assertEqual(result["action"], "")

    def test_invalid_access_settings(self):
        for values in ({"hover_time": 0}, {"observation_height": float("nan")}, {"access_speed": -1}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                ObservationAccessSettings(**values)
