"""Phase 3 calculates numbers and drawings, never vehicle commands."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from cyclist_preview_model import ReferenceRoute, VehicleResponsePreview, RESPONSE_DEFAULTS, response_settings


class ResponseTests(unittest.TestCase):
    def model(self, **settings):
        return VehicleResponsePreview(ReferenceRoute([(0, 0, 0), (50, 0, 0)]), 2, 10,
                                      dict(RESPONSE_DEFAULTS, **settings))

    def test_normal_early_and_late_points_are_fixed_offsets(self):
        for variant, selected in (("normal", 5), ("early", 4), ("late", 6)):
            model = self.model(variant=variant)
            self.assertEqual(model.normal_s, 5)
            self.assertEqual(model.selected_s, selected)
            self.assertEqual(model.update(10, selected - .1, 2, 2)["state"], "FOLLOWING")
            result = model.update(11, selected + .2, 2, 2)
            self.assertEqual(result["state"], "SLOWING")
            self.assertEqual(result["actual_start_route_m"], selected + .2)

    def test_following_and_slowness_never_raise_the_normal_target(self):
        model = self.model(following_speed=2)
        self.assertEqual(model.update(10, 2, .4, 1)["effective_speed_mps"], .4)
        self.assertEqual(model.update(11, 3, 5, 1)["effective_speed_mps"], 2)
        model.update(12, 5, 2, 2)
        result = model.update(13, 6, .1, 2)
        self.assertAlmostEqual(result["scenario_limit_mps"], 1.75)
        self.assertEqual(result["effective_speed_mps"], .1)

    def test_slows_with_same_jerk_and_rate_for_every_variant(self):
        for variant in ("normal", "early", "late"):
            model = self.model(variant=variant, following_speed=2)
            model.update(10, model.selected_s, 3, 2)
            self.assertAlmostEqual(model.update(10.5, 10, 3, 2)["scenario_limit_mps"], 1.9375)
            self.assertAlmostEqual(model.update(11, 10, 3, 2)["scenario_limit_mps"], 1.75)
            self.assertAlmostEqual(model.update(12, 10, 3, 2)["scenario_limit_mps"], 1.25)

    def test_zero_request_stays_zero_even_if_car_moves_back_or_target_increases(self):
        model = self.model()
        model.update(10, 5, 2, 2)
        result = model.update(15, 8, 2, 1)
        self.assertEqual(result["state"], "ZERO_SPEED_REQUESTED")
        self.assertEqual(model.update(20, 2, 20, 1)["effective_speed_mps"], 0)
        self.assertEqual(model.actual_start_s, 5)

    def test_zero_following_speed_is_allowed(self):
        model = self.model(following_speed=0)
        self.assertEqual(model.update(10, 2, 3, 1)["scenario_limit_mps"], 0)
        self.assertEqual(model.update(11, 5, 3, 1)["state"], "ZERO_SPEED_REQUESTED")

    def test_crossing_latches_despite_backward_pose_noise(self):
        model = self.model()
        model.update(10, 5.2, 2, 2)
        self.assertEqual(model.update(11, 4.8, 2, 2)["state"], "SLOWING")
        self.assertEqual(model.actual_start_s, 5.2)

    def test_pause_and_repeated_ros_time_do_not_advance_the_speed_profile(self):
        model = self.model()
        model.update(10, 5, 2, 2)
        expected = model.update(11, 6, 2, 2)["scenario_limit_mps"]
        model.update(11, 6, 2, 2, paused=True)
        self.assertEqual(model.update(100, 8, 2, 2, paused=True)["scenario_limit_mps"], expected)
        self.assertEqual(model.update(100, 8, 2, 2)["scenario_limit_mps"], expected)
        self.assertAlmostEqual(model.update(100.5, 8, 2, 2)["scenario_limit_mps"], .5)
        self.assertAlmostEqual(model.update(100.5, 8, 2, 2)["scenario_limit_mps"], .5)

    def test_forward_jump_advances_profile_backward_jump_requires_restart(self):
        model = self.model()
        model.update(10, 5, 2, 2)
        self.assertEqual(model.update(100, 10, 2, 2)["scenario_limit_mps"], 0)
        self.assertEqual(model.update(9, 2, 2, 2)["state"], "INVALIDATED")
        self.assertEqual(model.update(200, 2, 2, 2)["state"], "INVALIDATED")

    def test_missing_and_invalid_input_retains_last_accepted_numbers(self):
        model = self.model()
        waiting = model.update(10, 2, None, None)
        self.assertEqual(waiting["state"], "WAITING_FOR_INPUTS")
        self.assertIsNone(waiting["effective_speed_mps"])
        model.update(11, 5, 2, 2)
        good = model.update(12, 6, 2, 2)
        for s, nominal, measured, error in ((None, 2, 2, ""), (6, None, 2, ""),
                (6, 2, None, ""), (6, 2, 2, "TF missing"), (6, -1, 2, "")):
            result = model.update(13, s, nominal, measured, error=error)
            self.assertEqual(result["scenario_limit_mps"], good["scenario_limit_mps"])
            self.assertEqual(result["state"], "SLOWING")

    def test_low_speed_observation_needs_a_new_message_after_crossing(self):
        model = self.model()
        model.update(10, 5, 2, 0, speed_sequence=1)
        self.assertIsNone(model.update(11, 6, 2, 0, speed_sequence=1)["observed_low_speed"])
        result = model.update(12, 7, 2, .05, speed_sequence=2)
        self.assertEqual(result["observed_low_speed"]["route_distance_m"], 7)
        self.assertEqual(model.update(13, 8, 2, 0, speed_sequence=3)["observed_low_speed"], result["observed_low_speed"])
        self.assertEqual(result["state"], "SLOWING")

    def test_points_follow_curved_route_distance(self):
        route = ReferenceRoute([(0, 0, 0), (4, 0, 0), (4, 20, 0)])
        model = VehicleResponsePreview(route, 2, 10, dict(RESPONSE_DEFAULTS, variant="late"))
        self.assertEqual(route.at(model.selected_s)[0], (4, 2, 0))

    def test_bad_settings_and_unreachable_points_are_rejected(self):
        for patch in (dict(variant="unknown"), dict(jerk=0), dict(deceleration=0),
                dict(adjustment=-1), dict(following_speed=-1), dict(normal_start_distance=0),
                dict(following_speed=float("inf")), dict(jerk=True), dict(normal_start_distance=49),
                dict(variant="early", adjustment=3), dict(variant="early", adjustment=4)):
            with self.subTest(settings=patch), self.assertRaises(ValueError):
                self.model(**patch)
        with self.assertRaises(ValueError):
            response_settings({})


if __name__ == "__main__":
    unittest.main()
