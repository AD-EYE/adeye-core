"""Fixed-route cyclist animation only. No ROS or vehicle commands."""
import bisect
import math
import numbers


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise ValueError(name + " must be a number")
    try:
        value = float(value)
    except OverflowError:
        raise ValueError(name + " must be finite")
    if math.isnan(value) or math.isinf(value):
        raise ValueError(name + " must be finite")
    return value


class ReferenceRoute(object):
    def __init__(self, points):
        cleaned, distances = [], []
        for point in points:
            if len(point) != 3:
                raise ValueError("Route positions need x, y and z")
            point = tuple(number(v, "Route position") for v in point)
            if cleaned and point[:2] == cleaned[-1][:2]:
                continue
            distance = (distances[-1] + math.hypot(point[0] - cleaned[-1][0],
                        point[1] - cleaned[-1][1])) if cleaned else 0.0
            if distances and distance <= distances[-1]:
                raise ValueError("Route segment is too small to measure at this coordinate scale")
            distances.append(number(distance, "Route length"))
            cleaned.append(point)
        if len(cleaned) < 2:
            raise ValueError("Reference route needs two different XY positions")
        self.points, self.distances = tuple(cleaned), tuple(distances)
        self.length = distances[-1]

    def project(self, position, tolerance):
        x, y = (number(v, "Vehicle pose") for v in position)
        tolerance = number(tolerance, "Route match tolerance")
        if tolerance <= 0:
            raise ValueError("Route match tolerance must be positive")
        candidates = []
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = self.distances[i + 1] - self.distances[i]
            fraction = max(0.0, min(1.0, ((x - a[0]) * (dx / length) +
                               (y - a[1]) * (dy / length)) / length))
            lateral = math.hypot(x - a[0] - fraction * dx, y - a[1] - fraction * dy)
            if lateral <= tolerance:
                candidates.append((lateral, self.distances[i] + fraction * length))
        if not candidates:
            raise ValueError("Vehicle pose is outside the reference route corridor")
        candidates.sort()
        best = candidates[0]
        if any(abs(c[0] - best[0]) < 1e-6 and abs(c[1] - best[1]) > 1e-3
               for c in candidates[1:]):
            raise ValueError("Vehicle pose matches more than one place on the route")
        return best[1]

    def at(self, distance):
        distance = number(distance, "Route distance")
        if distance < -1e-8 or distance > self.length + 1e-8:
            raise ValueError("Cyclist position is outside the reference route")
        distance = max(0.0, min(self.length, distance))
        i = min(len(self.points) - 2, max(0, bisect.bisect_right(self.distances, distance) - 1))
        a, b = self.points[i], self.points[i + 1]
        fraction = (distance - self.distances[i]) / (self.distances[i + 1] - self.distances[i])
        xyz = tuple(a[k] + fraction * (b[k] - a[k]) for k in range(3))
        return xyz, math.atan2(b[1] - a[1], b[0] - a[0])

    def between(self, start, end):
        first, _ = self.at(start)
        last, _ = self.at(end)
        points = [first]
        points.extend(p for p, s in zip(self.points, self.distances) if start < s < end)
        if last != points[-1]:
            points.append(last)
        return points


class CyclistPreview(object):
    def __init__(self):
        self.state = "EMPTY"
        self.reason = "Preview only; choose a route and start explicitly"
        self.route = None
        self.elapsed = 0.0
        self.last_time = None

    def start(self, route, position, now, initial_distance=5.0, speed=1.0,
              cruise_distance=5.0, deceleration=0.5, match_tolerance=3.0):
        if self.state in ("RUNNING", "PAUSED"):
            raise ValueError("Reset the current preview before starting another")
        now = number(now, "ROS time")
        initial_distance = number(initial_distance, "Initial distance")
        speed = number(speed, "Cyclist speed")
        cruise_distance = number(cruise_distance, "Cruise distance")
        deceleration = number(deceleration, "Cyclist deceleration")
        match_tolerance = number(match_tolerance, "Route match tolerance")
        if now < 0 or initial_distance <= 0 or speed < 0 or cruise_distance < 0 or deceleration <= 0:
            raise ValueError("Use positive distance/deceleration and nonnegative speed/cruise distance")
        vehicle_s = route.project(position, match_tolerance)
        start_s = number(vehicle_s + initial_distance, "Cyclist start")
        cruise = cruise_distance if speed else 0.0
        stop_s = number(start_s + cruise + speed * speed / (2 * deceleration), "Cyclist stop")
        if stop_s > route.length + 1e-8:
            raise ValueError("Reference route is too short: need %.3f m, have %.3f m" % (stop_s, route.length))
        cruise_time = number(cruise / speed if speed else 0.0, "Cruise time")
        stop_time = number(cruise_time + speed / deceleration, "Stop time")
        # Save settings only after the whole new preview has passed its checks.
        self.route, self.start_s, self.stop_s = route, start_s, stop_s
        self.initial_vehicle_s = vehicle_s
        self.speed, self.cruise, self.deceleration = speed, cruise, deceleration
        self.cruise_time, self.stop_time = cruise_time, stop_time
        self.match_tolerance = match_tolerance
        self.elapsed, self.last_time = 0.0, now
        self.state, self.reason = "RUNNING", "PREVIEW ONLY - no vehicle commands"
        self.update(now)

    def update(self, now):
        now = number(now, "ROS time")
        if self.last_time is not None and now < self.last_time:
            self.invalidate("ROS time moved backwards; start a new preview explicitly")
        if self.state == "RUNNING":
            self.elapsed = min(self.stop_time, self.elapsed + max(0.0, now - self.last_time))
            if self.elapsed >= self.stop_time:
                self.state = "FINISHED"
                self.reason = "Virtual cyclist stopped; no vehicle command was sent"
        self.last_time = now
        return self.sample()

    def sample(self):
        if self.route is None:
            return None
        t = self.elapsed
        if t < self.cruise_time:
            travelled, speed, phase = self.speed * t, self.speed, "MOVING"
        else:
            slowing_time = min(self.speed / self.deceleration, max(0.0, t - self.cruise_time))
            travelled = self.cruise + self.speed * slowing_time - 0.5 * self.deceleration * slowing_time ** 2
            speed = max(0.0, self.speed - self.deceleration * slowing_time)
            phase = "STOPPED" if t >= self.stop_time else "SLOWING"
        s = min(self.stop_s, self.start_s + travelled)
        xyz, yaw = self.route.at(s)
        return dict(position=xyz, yaw=yaw, route_distance_m=s, phase=phase,
                    cyclist_speed_mps=speed if self.state == "RUNNING" else 0.0,
                    profile_speed_mps=speed, elapsed_s=self.elapsed)

    def pause(self, now):
        self.update(now)
        if self.state != "RUNNING":
            raise ValueError("Only a running preview can be paused")
        self.state, self.reason = "PAUSED", "Preview paused; no vehicle commands"

    def resume(self, now):
        self.update(now)
        if self.state != "PAUSED":
            raise ValueError("Only a paused preview can be resumed")
        self.state, self.reason = "RUNNING", "PREVIEW ONLY - no vehicle commands"

    def invalidate(self, reason):
        if self.route is not None:
            self.state, self.reason = "INVALIDATED", reason


RESPONSE_DEFAULTS = dict(variant="normal", normal_start_distance=3.0, adjustment=1.0,
                         following_speed=1.0, deceleration=0.5, jerk=0.5, stopped_speed=0.1)


def response_settings(values):
    if not isinstance(values, dict) or set(values) != set(RESPONSE_DEFAULTS):
        raise ValueError("Provide all vehicle calculation settings and no extra fields")
    if values["variant"] not in ("normal", "early", "late"):
        raise ValueError("Choose normal, early or late slowing")
    checked = {key: number(value, key) for key, value in values.items() if key != "variant"}
    if (checked["normal_start_distance"] <= 0 or checked["adjustment"] < 0 or
            checked["following_speed"] < 0 or checked["deceleration"] <= 0 or
            checked["jerk"] <= 0 or checked["stopped_speed"] < 0):
        raise ValueError("Start distance/slowing rate/jerk must be positive; other values may be zero")
    checked["variant"] = values["variant"]
    if checked["variant"] == "early" and checked["adjustment"] >= checked["normal_start_distance"]:
        raise ValueError("Early slowing must start ahead of the starting vehicle pose")
    return checked


class VehicleResponsePreview(object):
    """Calculate a speed ceiling only. Nothing here controls or predicts the car."""

    def __init__(self, route, initial_vehicle_s, now, settings):
        settings = response_settings(settings)
        normal_s = number(initial_vehicle_s + settings["normal_start_distance"], "Normal slowing point")
        shift = {"normal": 0, "early": -1, "late": 1}[settings["variant"]] * settings["adjustment"]
        selected_s = number(normal_s + shift, "Selected slowing point")
        if selected_s <= initial_vehicle_s:
            raise ValueError("Selected slowing point is at or behind the starting vehicle pose")
        if max(normal_s, selected_s) > route.length + 1e-8:
            raise ValueError("Reference route is too short for the normal or selected vehicle slowing point")
        route.at(normal_s)
        route.at(selected_s)
        self.route, self.settings = route, settings
        self.normal_s, self.selected_s = normal_s, selected_s
        self.state, self.reason = "WAITING_FOR_INPUTS", "Calculation only; waiting for selected speed and CAN speed"
        self.last_time = number(now, "ROS time")
        self.elapsed, self.paused = 0.0, False
        self.slowing_at = self.start_speed = self.crossing_speed_sequence = None
        self.limit = self.effective = self.nominal = self.measured = None
        self.vehicle_s = self.actual_start_s = self.observed_stop = None

    def invalidate(self, reason):
        self.state, self.reason = "INVALIDATED", reason

    def update(self, now, vehicle_s, nominal, measured, speed_sequence=0, paused=False, error=""):
        now = number(now, "ROS time")
        if now < self.last_time:
            self.invalidate("ROS time moved backwards; start a new calculation explicitly")
        if not self.paused:
            self.elapsed = number(self.elapsed + max(0.0, now - self.last_time), "Calculation elapsed time")
        self.last_time, self.paused = now, paused
        if self.state == "INVALIDATED":
            return self.snapshot()
        if paused:
            self.reason = "Calculation paused; retained numbers are not vehicle commands"
            return self.snapshot()
        if error or vehicle_s is None or nominal is None or measured is None:
            self.reason = error or "Waiting for vehicle pose, selected speed and CAN speed; retaining the last calculation"
            return self.snapshot()
        vehicle_s = number(vehicle_s, "Vehicle route position")
        nominal, measured = number(nominal, "Selected speed"), number(measured, "CAN speed")
        if nominal < 0 or measured < 0:
            self.reason = "Forward scenario only; negative speed input cannot update the calculation"
            return self.snapshot()
        self.vehicle_s, self.nominal, self.measured = vehicle_s, nominal, measured
        if self.state in ("WAITING_FOR_INPUTS", "FOLLOWING"):
            if vehicle_s < self.selected_s:
                self.state = "FOLLOWING"
                self.limit = self.settings["following_speed"]
            else:
                self.state, self.slowing_at = "SLOWING", self.elapsed
                self.actual_start_s = vehicle_s
                self.start_speed = min(nominal, self.settings["following_speed"])
                self.crossing_speed_sequence = speed_sequence
        if self.state in ("SLOWING", "ZERO_SPEED_REQUESTED"):
            t = max(0.0, self.elapsed - self.slowing_at)
            # Start gently, then keep the entered slowing rate. Late uses the same profile.
            a, jerk = self.settings["deceleration"], self.settings["jerk"]
            ramp = min(t, a / jerk)
            lost_speed = number(0.5 * jerk * ramp * ramp + a * max(0.0, t - ramp), "Speed reduction")
            self.limit = max(0.0, self.start_speed - lost_speed)
            if self.limit == 0:
                self.state = "ZERO_SPEED_REQUESTED"
            if (self.observed_stop is None and measured <= self.settings["stopped_speed"] and
                    speed_sequence > self.crossing_speed_sequence):
                self.observed_stop = dict(route_distance_m=vehicle_s, measured_speed_mps=measured,
                                          elapsed_s=self.elapsed)
        self.effective = min(nominal, self.limit)
        self.reason = "CALCULATION ONLY - no vehicle commands; zero request is not brake hold"
        return self.snapshot()

    def snapshot(self):
        return dict(state=self.state, reason=self.reason, calculation_only=True,
            settings=dict(self.settings), normal_start_route_m=self.normal_s,
            selected_start_route_m=self.selected_s, actual_start_route_m=self.actual_start_s,
            vehicle_route_m=self.vehicle_s, normal_speed_mps=self.nominal, measured_speed_mps=self.measured,
            scenario_limit_mps=self.limit, effective_speed_mps=self.effective,
            distance_to_start_m=None if self.vehicle_s is None else self.selected_s - self.vehicle_s,
            observed_low_speed=self.observed_stop, elapsed_s=self.elapsed, paused=self.paused)
