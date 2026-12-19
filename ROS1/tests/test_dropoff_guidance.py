"""Release confirmation supplements acknowledgements without replacing legacy settling."""

import unittest

from drone_sorting.mission.delivery_guidance import DeliverySettings
from drone_sorting.mission.dropoff_guidance import DropoffGuidance


class DropoffConfirmationTests(unittest.TestCase):
    position = (12, 55, 1.4)

    def released(self, required=True):
        guidance = DropoffGuidance(DeliverySettings(), .03, require_delivery_confirmation=required)
        self.assertEqual(guidance.update_command(self.position, 100)["action"], "DROP")
        self.assertEqual(guidance.update_command(self.position, 100.1)["action"], "")
        return guidance

    def test_required_confirmation_waits_for_acknowledgement_and_minimum_settling(self):
        guidance = self.released()
        self.assertEqual(guidance.update_command(self.position, 100.2, True)["phase"], "WAIT_FOR_DROP")
        guidance.acknowledge("DROP_DONE", 101)
        self.assertEqual(guidance.update_command(self.position, 102.9, True)["phase"], "SETTLE")
        self.assertEqual(guidance.update_command(self.position, 103, False)["phase"], "SETTLE")
        self.assertEqual(guidance.update_command(self.position, 103.1, True)["phase"], "COMPLETE")

    def test_missing_confirmation_times_out_from_acknowledgement(self):
        guidance = self.released()
        guidance.acknowledge("DROP_DONE", 101)
        self.assertEqual(guidance.update_command(self.position, 111)["phase"], "SETTLE")
        command = guidance.update_command(self.position, 111.001, True)
        self.assertEqual(command["phase"], "FAILED")
        self.assertEqual(command["reason"], "delivery_confirmation_timeout")
        self.assertEqual(command["speed"], 0)

    def test_timer_only_legacy_completion_is_preserved(self):
        guidance = self.released(required=False)
        guidance.acknowledge("DROP_DONE", 101)
        self.assertEqual(guidance.update_command(self.position, 103)["phase"], "COMPLETE")
        # Legacy profiles may select a settling interval longer than the unused timeout.
        DropoffGuidance(DeliverySettings(settle_time=20), .03)

    def test_confirmation_timeout_validation(self):
        for value in (True, "10", None, 0, -1, 2, float("nan"), float("inf")):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "delivery_confirmation_timeout"):
                DropoffGuidance(DeliverySettings(), .03, require_delivery_confirmation=True,
                                delivery_confirmation_timeout=value)
