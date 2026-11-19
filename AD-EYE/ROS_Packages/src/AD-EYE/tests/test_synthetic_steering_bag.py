"""Check feedback-derived replay input without ROS or a real bag."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from make_synthetic_steering_bag import replay_messages, steering_from_feedback


class Float64(object):
    _type = "std_msgs/Float64"

    def __init__(self, data):
        self.data = data


class SyntheticSteeringTests(unittest.TestCase):
    def test_feedback_sign_is_reversed_without_unit_conversion(self):
        for degrees in [-35, -10, 0, 10, 35]:
            angle = math.radians(degrees)
            self.assertEqual(steering_from_feedback(angle), -angle)
            self.assertEqual(steering_from_feedback(angle, 1), angle)

    def test_samples_are_not_clipped(self):
        self.assertEqual(steering_from_feedback(0.8), -0.8)

    def test_invalid_numbers_and_sign_are_rejected(self):
        for value in [float("nan"), float("inf"), -float("inf")]:
            with self.assertRaises(ValueError):
                steering_from_feedback(value)
        with self.assertRaises(ValueError):
            steering_from_feedback(0.1, 0)

    def test_acceleration_and_each_streams_timestamps_are_preserved(self):
        acceleration = Float64(0.25)
        stamps = [object(), object(), object()]
        rows = [("/sending_angle", Float64(0.1), stamps[0]),
                ("/acceleration_requested_phy", acceleration, stamps[1]),
                ("/sending_angle", Float64(-0.2), stamps[2])]
        result = list(replay_messages(rows, Float64))
        self.assertEqual([row[0] for row in result],
                         ["/steering_requested_phy", "/acceleration_requested_phy", "/steering_requested_phy"])
        self.assertEqual([row[1].data for row in result], [-0.1, 0.25, 0.2])
        self.assertIs(result[1][1], acceleration)
        for index in range(3):
            self.assertIs(result[index][2], stamps[index])
        self.assertEqual(rows[0][1].data, 0.1)

    def test_existing_steering_commands_are_not_used(self):
        self.assertEqual(list(replay_messages([
            ("/steering_requested_phy", Float64(0.5), object()),
            ("/old_steering_requested_phy", Float64(0.6), object())], Float64)), [])

    def test_wrong_message_type_is_rejected(self):
        message = Float64(0.1)
        message._type = "std_msgs/Float32"
        with self.assertRaises(ValueError):
            list(replay_messages([("/sending_angle", message, object())], Float64))


if __name__ == "__main__":
    unittest.main()
