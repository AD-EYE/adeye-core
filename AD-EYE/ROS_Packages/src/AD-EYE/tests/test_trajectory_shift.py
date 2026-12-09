"""Geometry checks only: no ROS messages are sent to the car."""
import copy
import importlib.util
import math
import os
import types
import unittest


SOURCE = os.path.join(os.path.dirname(__file__), "..", "src", "trajectory_shift.py")
SPEC = importlib.util.spec_from_file_location("trajectory_shift", SOURCE)
ENGINE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ENGINE)
Shift = ENGINE.LateralTrajectoryShift
NS = types.SimpleNamespace


def lane(points, angle=0.0, frame="map"):
    waypoints = []
    for index, (x, y) in enumerate(points):
        waypoints.append(NS(
            pose=NS(header=NS(frame_id=frame, stamp=13), pose=NS(
                position=NS(x=x, y=y, z=2.0),
                orientation=NS(x=0.0, y=0.0, z=math.sin(angle / 2), w=math.cos(angle / 2)))),
            twist=NS(header=NS(stamp=17), twist=NS(linear=NS(x=1.5 + index / 100.0))),
            gid=100 + index, lane_id=5, stop_line_id=8, dtlane=NS(dir=angle, r=100.0),
            wpstate=NS(steering_state=0), cost=5.0, time_cost=2.0))
    return NS(header=NS(frame_id=frame, stamp=12), waypoints=waypoints,
              lane_id=5, is_blocked=False, cost=7.0)


def positions(message):
    return [(w.pose.pose.position.x, w.pose.pose.position.y) for w in message.waypoints]


class GeometryTests(unittest.TestCase):
    def straight(self):
        return lane([(float(x), 0.0) for x in range(21)])

    def test_left_shift_transitions_then_stays_shifted(self):
        result = Shift(2.0, 10.0).apply(self.straight(), 0.0)
        points = positions(result)
        self.assertEqual(points[0], (0.0, 0.0))
        self.assertEqual(points[5], (5.0, 1.0))
        for x, y in points[10:]:
            self.assertEqual(y, 2.0)

    def test_right_shift_and_zero_shift(self):
        source = self.straight()
        self.assertEqual(positions(Shift(-2.0, 10.0).apply(source, 0.0))[10], (10.0, -2.0))
        result = Shift(0.0, 10.0).apply(source, 0.0)
        self.assertEqual(result, source)
        self.assertIsNot(result, source)

    def test_side_is_relative_to_path_not_map_axes(self):
        for angle in (0.0, math.pi / 2, math.pi, -math.pi / 2, 0.73):
            points = [(x * math.cos(angle), x * math.sin(angle)) for x in range(21)]
            result = Shift(2.0, 10.0).apply(lane(points, angle), 10.0)
            for original, shifted in zip(points, positions(result)):
                self.assertAlmostEqual(shifted[0] - original[0], -2.0 * math.sin(angle))
                self.assertAlmostEqual(shifted[1] - original[1], 2.0 * math.cos(angle))

    def test_curved_path_uses_local_direction(self):
        points = [(20 * math.sin(i / 30.0), 20 * (1 - math.cos(i / 30.0))) for i in range(21)]
        shifted = positions(Shift(1.0, 5.0).apply(lane(points), 5.0))
        for index in range(1, len(points) - 1):
            dx = points[index + 1][0] - points[index - 1][0]
            dy = points[index + 1][1] - points[index - 1][1]
            length = math.hypot(dx, dy)
            self.assertAlmostEqual(shifted[index][0] - points[index][0], -dy / length)
            self.assertAlmostEqual(shifted[index][1] - points[index][1], dx / length)

    def test_small_site_shift_on_u_turn_follows_local_left_and_preserves_speed(self):
        points = [(3 * math.sin(i * math.pi / 60),
                   3 * (1 - math.cos(i * math.pi / 60))) for i in range(61)]
        source = lane(points)
        for shift in (0.2, -0.2):
            result = Shift(shift, 4.0).apply(source, 0.0)
            shifted = positions(result)
            self.assertEqual(shifted[0], points[0])
            for index in range(1, len(points) - 1):
                offset = math.hypot(shifted[index][0] - points[index][0],
                                    shifted[index][1] - points[index][1])
                self.assertLessEqual(offset, abs(shift) + 1e-9)
                if index >= 26:
                    dx = points[index + 1][0] - points[index - 1][0]
                    dy = points[index + 1][1] - points[index - 1][1]
                    length = math.hypot(dx, dy)
                    self.assertAlmostEqual(shifted[index][0] - points[index][0], -shift * dy / length)
                    self.assertAlmostEqual(shifted[index][1] - points[index][1], shift * dx / length)
            self.assertEqual([w.twist for w in result.waypoints], [w.twist for w in source.waypoints])

    def test_heading_follows_modified_geometry_and_quaternion_is_normalized(self):
        result = Shift(2.0, 10.0).apply(self.straight(), 0.0)
        points = positions(result)
        for index, waypoint in enumerate(result.waypoints):
            before, after = points[max(0, index - 1)], points[min(len(points) - 1, index + 1)]
            expected = math.atan2(after[1] - before[1], after[0] - before[0])
            q = waypoint.pose.pose.orientation
            self.assertAlmostEqual(2 * math.atan2(q.z, q.w), expected)
            self.assertAlmostEqual(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0)

    def test_original_and_non_geometry_fields_stay_unchanged(self):
        source = self.straight()
        original = copy.deepcopy(source)
        result = Shift(2.0, 10.0).apply(source, 0.0)
        self.assertEqual(source, original)
        self.assertEqual(result.header, source.header)
        for before, after in zip(source.waypoints, result.waypoints):
            expected = copy.deepcopy(before)
            expected.pose.pose.position.x = after.pose.pose.position.x
            expected.pose.pose.position.y = after.pose.pose.position.y
            expected.pose.pose.orientation = after.pose.pose.orientation
            self.assertEqual(expected, after)
            self.assertIsNot(before, after)

    def test_repeated_application_to_nominal_input_does_not_accumulate(self):
        source = self.straight()
        engine = Shift(2.0, 10.0)
        self.assertEqual(engine.apply(source, 0.0), engine.apply(source, 0.0))
        self.assertEqual(positions(source)[-1][1], 0.0)

    def test_trimmed_update_keeps_transition_position(self):
        source = self.straight()
        engine = Shift(2.0, 10.0)
        initial = engine.apply(source, 0.0)
        updated = copy.deepcopy(source)
        updated.waypoints = updated.waypoints[5:]
        later = engine.apply(updated, 5.0)
        self.assertEqual(positions(initial)[5:], positions(later))

    def test_behind_start_and_after_transition(self):
        result = Shift(2.0, 10.0).apply(self.straight(), -5.0)
        self.assertEqual([y for x, y in positions(result)[:6]], [0.0] * 6)
        self.assertEqual([y for x, y in positions(result)[15:]], [2.0] * 6)

    def test_requires_progress_argument(self):
        with self.assertRaises(TypeError):
            Shift(2.0, 10.0).apply(self.straight())

    def test_duplicate_positions_are_preserved(self):
        source = lane([(0, 0), (0, 0), (5, 0), (10, 0), (10, 0)])
        result = Shift(2.0, 10.0).apply(source, 0.0)
        self.assertEqual(len(result.waypoints), 5)
        self.assertEqual(positions(result)[0], positions(result)[1])
        self.assertEqual(positions(result)[-1], positions(result)[-2])

    def test_transition_has_flat_ends(self):
        self.assertEqual(ENGINE.smooth_fraction(0.0, 10.0), 0.0)
        self.assertEqual(ENGINE.smooth_fraction(10.0, 10.0), 1.0)
        self.assertLess(ENGINE.smooth_fraction(0.001, 10.0), 1e-9)
        self.assertLess(1 - ENGINE.smooth_fraction(9.999, 10.0), 1e-9)

    def test_reverse_facing_heading_and_negative_speeds_are_preserved(self):
        source = lane([(float(x), 0.0) for x in range(21)], angle=math.pi)
        for waypoint in source.waypoints:
            waypoint.twist.twist.linear.x = -1.0
        result = Shift(2.0, 10.0).apply(source, 0.0)
        q = result.waypoints[15].pose.pose.orientation
        self.assertAlmostEqual(abs(2 * math.atan2(q.z, q.w)), math.pi)
        self.assertEqual(result.waypoints[15].twist.twist.linear.x, -1.0)

    def test_road_tilt_is_preserved(self):
        source = lane([(float(x), 0.0) for x in range(21)])
        for waypoint in source.waypoints:
            waypoint.pose.pose.orientation.x = math.sin(0.1)
            waypoint.pose.pose.orientation.w = math.cos(0.1)
        result = Shift(2.0, 10.0).apply(source, 0.0)
        q = result.waypoints[5].pose.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.assertAlmostEqual(roll, 0.2)


class InvalidGeometryTests(unittest.TestCase):
    def test_invalid_settings(self):
        for value in (float("nan"), float("inf"), -float("inf"), True, "not a number", None):
            with self.assertRaises(ValueError):
                Shift(value, 10.0)
            with self.assertRaises(ValueError):
                Shift(2.0, value)
        for value in (0.0, -1.0):
            with self.assertRaises(ValueError):
                Shift(2.0, value)

    def test_bad_progress(self):
        for value in (float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                Shift(2, 10).apply(lane([(0, 0), (10, 0)]), value)

    def test_empty_single_point_and_all_duplicate_paths(self):
        for points in ([], [(0, 0)], [(0, 0), (0, 0)]):
            with self.assertRaises(ValueError):
                Shift(2, 10).apply(lane(points), 0.0)

    def test_nonfinite_coordinates_and_speed(self):
        for field in ("x", "y", "z", "speed"):
            source = lane([(0, 0), (10, 0)])
            if field == "speed":
                source.waypoints[0].twist.twist.linear.x = float("nan")
            else:
                setattr(source.waypoints[0].pose.pose.position, field, float("inf"))
            with self.assertRaises(ValueError):
                Shift(2, 10).apply(source, 0.0)

    def test_missing_fields_have_clear_error(self):
        with self.assertRaises(ValueError):
            Shift(2, 10).apply(NS(), 0.0)

    def test_empty_legacy_frames_allowed_but_mixed_frames_rejected(self):
        source = lane([(0, 0), (10, 0)], frame="")
        result = Shift(2, 10).apply(source, 0.0)
        self.assertEqual(result.header.frame_id, "")
        source.waypoints[1].pose.header.frame_id = "world"
        with self.assertRaises(ValueError):
            Shift(2, 10).apply(source, 0.0)
        with self.assertRaises(ValueError):
            Shift(2, 10, frame_id="")

    def test_slash_prefixed_frames_are_equivalent(self):
        Shift(2, 10).apply(lane([(0, 0), (10, 0)], frame="/map"), 0.0)

    def test_immediate_u_turn_is_rejected(self):
        with self.assertRaises(ValueError):
            Shift(2, 10).apply(lane([(0, 0), (1, 0), (0, 0)]), 0.0)

    def test_offset_that_folds_a_tight_curve_is_rejected(self):
        points = [(math.sin(i / 10.0), 1 - math.cos(i / 10.0)) for i in range(21)]
        with self.assertRaises(ValueError):
            Shift(3, 10).apply(lane(points), 10.0)

    def test_overflow_is_rejected(self):
        with self.assertRaises(ValueError):
            Shift(1e308, 10).apply(lane([(0, 1e308), (10, 1e308), (20, 1e308)]), 10.0)

    def test_invalid_quaternion_is_rejected_without_changing_original(self):
        for bad in (0.0, float("nan"), float("inf")):
            source = lane([(0, 0), (10, 0)])
            q = source.waypoints[0].pose.pose.orientation
            q.w = bad
            with self.assertRaises(ValueError):
                Shift(2, 10).apply(source, 0.0)
            self.assertEqual(positions(source), [(0, 0), (10, 0)])


if __name__ == "__main__":
    unittest.main()
