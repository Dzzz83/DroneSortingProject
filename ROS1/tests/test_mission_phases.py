"""Mission stage ownership and the boundary between travel and package positioning."""

import unittest

from drone_sorting.mission.delivery_guidance import DeliveryGuidance, ObservationAccessSettings


class MissionPhaseTests(unittest.TestCase):
    def test_travel_arrival_and_hover_activate_pickup_once(self):
        mission = DeliveryGuidance(access_settings=ObservationAccessSettings())
        self.assertEqual(mission.stage, "TRAVEL_TO_PICKUP")
        self.assertEqual(mission.update_command((34, 10, 2), 100)["movement"], "TRAVEL")
        mission.update_command((34, 10, 6), 101)
        mission.update_command((34, 25, 6), 102)
        self.assertEqual(mission.stage, "TRAVEL_TO_PICKUP")
        self.assertEqual(mission.update_command((34, 25, 6), 103)["movement"], "HOLD")
        self.assertEqual(mission.stage, "PICKUP")
        for now in (103.1, 103.2):
            self.assertEqual(mission.update_command((34, 25, 6), now)["movement"], "POSITION")
            self.assertEqual(mission.stage, "PICKUP")
        self.assertEqual(mission.pickup_started_time, 103)

    def test_pickup_completion_requires_acknowledgement_then_completed_lift(self):
        mission = DeliveryGuidance()
        mission.pickup.center = (34, 25, .3)
        mission.pickup.transition("WAIT_FOR_PICKUP", 100)
        mission.acknowledge("DROP_DONE", 100)
        mission.update_command((34, 25, 1.25), 100)
        self.assertEqual(mission.stage, "PICKUP")
        mission.acknowledge("PICKUP_DONE", 101)
        lifting = mission.update_command((34, 25, 1.25), 101)
        self.assertEqual(lifting["movement"], "POSITION")
        self.assertEqual(mission.stage, "PICKUP")
        completed = mission.update_command((34, 25, 2.25), 102)
        self.assertEqual(completed["movement"], "HOLD")
        self.assertEqual(mission.stage, "TRAVEL_TO_DROPOFF")
        self.assertEqual(mission.update_command((34, 25, 2.25), 102.1)["movement"], "TRAVEL")
        mission.acknowledge("PICKUP_DONE", 102.2)
        self.assertEqual(mission.stage, "TRAVEL_TO_DROPOFF")

    def test_pickup_only_holds_and_experimental_navigation_takes_precedence(self):
        for navigate, expected in ((False, "HOLD_AFTER_PICKUP"), (True, "TRAVEL_TO_DROPOFF")):
            with self.subTest(navigate=navigate):
                mission = DeliveryGuidance(stop_after_pickup=True, navigate_after_pickup=navigate)
                mission.pickup.center = (34, 25, .3)
                mission.pickup.transition("LIFT", 100)
                mission.update_command((34, 25, 2.25), 100)
                self.assertEqual(mission.stage, expected)
                self.assertEqual(mission.update_command((34, 25, 2.25), 100.1)["speed"], 0)

    def test_failed_pickup_cannot_be_resumed_by_late_acknowledgement(self):
        mission = DeliveryGuidance()
        mission.pickup.transition("WAIT_FOR_PICKUP", 100)
        self.assertEqual(mission.update_command((0, 0, 3), 106)["movement"], "HOLD")
        mission.acknowledge("PICKUP_DONE", 107)
        self.assertEqual(mission.stage, "FAILED")
        self.assertEqual(mission.update_command((0, 0, 3), 107)["speed"], 0)

    def test_experimental_arrival_holds_without_starting_dropoff(self):
        mission = DeliveryGuidance(navigate_after_pickup=True)
        mission.pickup.center = (34, 25, .3)
        mission.pickup.transition("LIFT", 100)
        mission.update_command((34, 25, 2.25), 100)
        destination = mission.navigation.destination
        for now in (101, 101.5, 102):
            mission.navigation.receive_course(1, False, now)
            mission.navigation.receive_position(destination, now)
            command = mission.update_command(destination, now)
        self.assertEqual(mission.stage, "HOLD_AT_DROPOFF")
        self.assertEqual(command["movement"], "HOLD")
        self.assertEqual(command["action"], "")
        self.assertEqual(mission.dropoff.phase, "LOWER")
