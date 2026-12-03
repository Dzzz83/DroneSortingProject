"""Validate the complete movement instruction before changing any command field."""

import json
import unittest

from drone_sorting.interfaces.movement_request import MovementRequest


class MovementRequestTests(unittest.TestCase):
    def setUp(self):
        self.request = MovementRequest("TRAVEL", (1, 2, 3), .5, 100, True, 2)

    def decode(self, **changes):
        data = json.loads(self.request.encode())
        data.update(changes)
        return MovementRequest.decode(json.dumps(data), 100, 1)

    def test_round_trip_and_freshness_boundary(self):
        self.assertEqual(self.decode(), self.request)
        self.assertEqual(self.decode(issued_time=99.5).issued_time, 99.5)
        for stamp in (99.499, 100.001, float("nan"), True, "100"):
            with self.subTest(issued_time=stamp), self.assertRaises(ValueError):
                self.decode(issued_time=stamp)

    def test_invalid_fields_cannot_partially_update_an_instruction(self):
        cases = {
            "mode": ("LIFT", None, []),
            "target": ([], [1, 2], [1, 2, float("nan")], [True, 2, 3], "123"),
            "speed": (-.1, 1.001, float("inf"), "0.5", True, None),
            "requires_package": (1, "true", None),
            "reset_sequence": (-1, True, "2", 1.5),
        }
        for field, values in cases.items():
            for value in values:
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.decode(**{field: value})

    def test_malformed_or_incomplete_payload_is_rejected(self):
        for payload in ("invalid", "null", "[]", "{}", "1"):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                MovementRequest.decode(payload, 100, 1)

    def test_hold_requires_zero_speed_and_non_course_workflows_allow_no_epoch(self):
        self.assertEqual(self.decode(mode="HOLD", speed=0).mode, "HOLD")
        with self.assertRaises(ValueError):
            self.decode(mode="HOLD", speed=.1)
        self.assertIsNone(self.decode(reset_sequence=None).reset_sequence)
