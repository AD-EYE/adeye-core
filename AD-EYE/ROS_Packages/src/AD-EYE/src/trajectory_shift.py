"""Calculate a lateral path shift without ROS, timers or car commands."""

import copy
import math


def checked_number(value, name):
    if isinstance(value, bool):
        raise ValueError("%s must be a finite number" % name)
    try:
        number = float(value)
    except (ValueError, TypeError, OverflowError):
        raise ValueError("%s must be a finite number" % name)
    if math.isnan(number) or math.isinf(number):
        raise ValueError("%s must be a finite number" % name)
    return number


def smooth_fraction(distance, length):
    if distance <= 0.0:
        return 0.0
    if distance >= length:
        return 1.0
    fraction = distance / length
    # Start and finish the sideways transition gradually.
    value = fraction ** 3 * (10.0 - 15.0 * fraction + 6.0 * fraction ** 2)
    return max(0.0, min(1.0, value))


def tangents(points):
    directions = []
    for index in range(len(points)):
        before = points[max(0, index - 1)]
        after = points[min(len(points) - 1, index + 1)]
        dx, dy = after[0] - before[0], after[1] - before[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9 or math.isnan(length) or math.isinf(length):
            raise ValueError("Path has no clear direction at waypoint %s" % index)
        directions.append((dx / length, dy / length))
    return directions


def shifted_orientation(orientation, original_direction, shifted_direction):
    values = [checked_number(getattr(orientation, name), "Waypoint orientation")
              for name in ("x", "y", "z", "w")]
    scale = max(abs(value) for value in values)
    if scale <= 1e-12:
        raise ValueError("Waypoint orientation must not be a zero quaternion")
    values = [value / scale for value in values]
    length = math.sqrt(sum(value * value for value in values))
    x, y, z, w = [value / length for value in values]
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    original_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    original_tangent = math.atan2(original_direction[1], original_direction[0])
    yaw = math.atan2(shifted_direction[1], shifted_direction[0])
    # Keep road tilt and whether the car faces along or against the path.
    if math.cos(original_yaw - original_tangent) < 0.0:
        yaw += math.pi
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class LateralTrajectoryShift(object):
    """Positive metres means left of the ordered path; negative means right.

    Always apply to the ORIGINAL incoming planner message, never a shifted
    output. start_distance_m is the signed distance along that original path
    from the fixed transition start to the message's first waypoint. The test
    session tracks that start across planner updates; this class does not activate
    a fault or estimate progress from elapsed time.
    """

    def __init__(self, shift_m, transition_length_m, frame_id="map"):
        self.shift_m = checked_number(shift_m, "Shift distance")
        self.transition_length_m = checked_number(transition_length_m, "Transition length")
        if self.transition_length_m <= 0.0:
            raise ValueError("Transition length must be greater than zero")
        if not isinstance(frame_id, (str, type(u""))):
            raise ValueError("The path's coordinate frame must be specified")
        self.frame_id = frame_id.lstrip("/")
        if not self.frame_id:
            raise ValueError("The path's coordinate frame must be specified")

    def apply(self, lane, start_distance_m):
        start_distance = checked_number(start_distance_m, "Distance from transition start")
        try:
            return self._apply(lane, start_distance)
        except AttributeError as error:
            raise ValueError("Missing trajectory fields: %s" % error)

    def _apply(self, lane, start_distance):
        points, indices, distances = [], [], []
        distance = 0.0
        for header in [lane.header] + [waypoint.pose.header for waypoint in lane.waypoints]:
            frame = header.frame_id.lstrip("/")
            # Older OpenPlanner messages leave these names empty. Do not mix frames.
            if frame and frame != self.frame_id:
                raise ValueError("Trajectory frame %s does not match %s" % (frame, self.frame_id))
        for waypoint in lane.waypoints:
            position = waypoint.pose.pose.position
            point = (checked_number(position.x, "Waypoint x"),
                     checked_number(position.y, "Waypoint y"))
            checked_number(position.z, "Waypoint z")
            checked_number(waypoint.twist.twist.linear.x, "Waypoint speed")
            if not points or point != points[-1]:
                if points:
                    distance += math.hypot(point[0] - points[-1][0], point[1] - points[-1][1])
                points.append(point)
                distances.append(checked_number(distance + start_distance, "Path distance"))
            indices.append(len(points) - 1)
        if len(points) < 2:
            raise ValueError("Trajectory needs at least two different positions")
        original_tangents = tangents(points)
        output = copy.deepcopy(lane)
        if self.shift_m == 0.0:
            return output

        shifted = []
        for point, direction, progress in zip(points, original_tangents, distances):
            offset = self.shift_m * smooth_fraction(progress, self.transition_length_m)
            shifted.append((checked_number(point[0] - direction[1] * offset, "Shifted x"),
                            checked_number(point[1] + direction[0] * offset, "Shifted y")))
        for index in range(len(points) - 1):
            original_dx = points[index + 1][0] - points[index][0]
            original_dy = points[index + 1][1] - points[index][1]
            shifted_dx = shifted[index + 1][0] - shifted[index][0]
            shifted_dy = shifted[index + 1][1] - shifted[index][1]
            # A large offset on a tight bend can fold the path back on itself.
            progress = shifted_dx * original_dx + shifted_dy * original_dy
            if checked_number(progress, "Shifted segment direction") <= 0.0:
                raise ValueError("Shift collapses or reverses path segment %s" % index)
        shifted_tangents = tangents(shifted)
        for waypoint, index in zip(output.waypoints, indices):
            position = waypoint.pose.pose.position
            position.x, position.y = shifted[index]
            orientation = waypoint.pose.pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = shifted_orientation(
                orientation, original_tangents[index], shifted_tangents[index])
        return output
