"""Track one trajectory test. No ROS calls or actuator commands here."""
import copy
import math

from trajectory_shift import LateralTrajectoryShift, checked_number


def path_points(lane):
    points = []
    for waypoint in lane.waypoints:
        position = waypoint.pose.pose.position
        point = (checked_number(position.x, "Waypoint x"),
                 checked_number(position.y, "Waypoint y"))
        if not points or point != points[-1]:
            points.append(point)
    if len(points) < 2:
        raise ValueError("Trajectory needs at least two different positions")
    return points


def project(points, point, tolerance, direction=None):
    candidates, travelled = [], 0.0
    for index, (before, after) in enumerate(zip(points, points[1:])):
        dx, dy = after[0] - before[0], after[1] - before[1]
        length = checked_number(math.hypot(dx, dy), "Segment length")
        if length <= 1e-9:
            continue
        fraction = ((point[0] - before[0]) * (dx / length) +
                    (point[1] - before[1]) * (dy / length)) / length
        # A rolling path may move its first point slightly backwards. Preserve
        # that signed distance instead of slowly moving the transition start.
        if index == 0 and -tolerance <= fraction * length < 0.0:
            pass
        elif index == len(points) - 2 and length < fraction * length <= length + tolerance:
            pass
        else:
            fraction = max(0.0, min(1.0, fraction))
        lateral = math.hypot(point[0] - before[0] - fraction * dx,
                             point[1] - before[1] - fraction * dy)
        aligned = direction is None or (direction[0] * dx + direction[1] * dy) / length >= math.cos(math.pi / 4)
        if lateral <= tolerance and aligned:
            candidates.append((lateral, travelled + fraction * length))
        travelled += length
    if not candidates:
        raise ValueError("Trajectory cannot be matched to the fixed transition start")
    candidates.sort()
    best = candidates[0]
    if any(abs(other[0] - best[0]) <= 1e-6 and abs(other[1] - best[1]) > 2 * tolerance
           for other in candidates[1:]):
        raise ValueError("Trajectory match is ambiguous at a crossing")
    return best[1]


class TrajectoryShiftSession(object):
    def __init__(self, frame_id="map", match_tolerance_m=1.0, interrupted=False):
        self.frame_id = frame_id.lstrip("/")
        self.match_tolerance = checked_number(match_tolerance_m, "Path match tolerance")
        if self.match_tolerance <= 0.0 or not self.frame_id:
            raise ValueError("A coordinate frame and positive path match tolerance are required")
        self.state = "ACTIVE" if interrupted else "INACTIVE"
        self.reason = "RESTARTED_ACTIVE_TEST_DRIVER_TAKEOVER_REQUIRED" if interrupted else "PASS_THROUGH"
        self.vehicle_state = None
        self.ad_valid = False
        self.pose = None
        self.nominal = None
        self.last_good_nominal = None
        self.engine = None
        self.reference = None
        self.start_distance = None

    def set_pose(self, x, y):
        self.pose = (checked_number(x, "Car x"), checked_number(y, "Car y"))

    def observe_ad(self, state):
        self.vehicle_state, self.ad_valid = state, True
        released = None
        if self.state == "ACTIVE" and state != "ENGAGED":
            released = self.last_good_nominal
            self.state, self.reason = "TAKEN_OVER", "AD_DISENGAGED_TEST_ENDED"
            self.engine = self.reference = self.start_distance = None
            self.nominal = self.pose = self.last_good_nominal = None
        return released

    def prepare_activation(self, shift_m, transition_length_m):
        if self.state == "ACTIVE":
            raise ValueError("A trajectory test is already active; driver takeover is required")
        if not self.ad_valid or self.vehicle_state != "ENGAGED":
            raise ValueError("ros2can must report ENGAGED before activation")
        if self.nominal is None or self.pose is None:
            raise ValueError("A nominal trajectory and car pose are required")
        engine = LateralTrajectoryShift(shift_m, transition_length_m, self.frame_id)
        if engine.shift_m == 0.0:
            raise ValueError("Shift distance must not be zero when starting a test")
        points = path_points(self.nominal)
        start = -project(points, self.pose, self.match_tolerance)
        result = engine.apply(self.nominal, start)
        return engine, points, start, result

    def commit_activation(self, prepared):
        self.engine, self.reference, self.start_distance, result = prepared
        self.last_good_nominal = copy.deepcopy(self.nominal)
        self.state, self.reason = "ACTIVE", "SHIFT_ACTIVE_UNTIL_TAKEOVER"
        return result

    def trajectory(self, lane):
        self.nominal = copy.deepcopy(lane)
        if self.state != "ACTIVE":
            return lane
        if self.engine is None:
            return None
        try:
            points = path_points(lane)
            dx, dy = points[1][0] - points[0][0], points[1][1] - points[0][1]
            length = math.hypot(dx, dy)
            start = self.start_distance + project(
                self.reference, points[0], self.match_tolerance, (dx / length, dy / length))
            result = self.engine.apply(lane, start)
        except (ValueError, AttributeError, TypeError, OverflowError) as error:
            self.reason = "Trajectory update rejected - driver takeover required: " + str(error)
            return None
        # Save progress only after accepting the entire update.
        self.reference, self.start_distance = points, start
        self.last_good_nominal = copy.deepcopy(lane)
        self.reason = "SHIFT_ACTIVE_UNTIL_TAKEOVER"
        return result
