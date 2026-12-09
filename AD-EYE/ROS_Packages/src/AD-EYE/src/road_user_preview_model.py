"""Visual road users on a frozen route. No ROS or vehicle commands."""
import math

from cyclist_preview_model import CyclistPreview, number
from road_user_scenarios import checked_selection


CROSSING_DEFAULTS = dict(start_side_distance=3.0, finish_side_distance=3.0)


def crossing_settings(values):
    if not isinstance(values, dict) or set(values) != set(CROSSING_DEFAULTS):
        raise ValueError("Provide start_side_distance and finish_side_distance, with no extra fields")
    checked = {key: number(value, key) for key, value in values.items()}
    if any(value <= 0 for value in checked.values()):
        raise ValueError("Crossing side distances must be positive")
    return checked


class ScenarioCyclistPreview(CyclistPreview):
    def __init__(self, kind):
        super(ScenarioCyclistPreview, self).__init__()
        checked_selection(dict(kind=kind, crossing_direction=None))
        if kind == "jaywalker":
            raise ValueError("Use the pedestrian model for a jaywalker")
        self.scenario_kind = kind

    def sample(self):
        sample = super(ScenarioCyclistPreview, self).sample()
        if sample is not None:
            sample.update(scenario_kind=self.scenario_kind, actor_type="cyclist", speed_mps=sample["cyclist_speed_mps"])
        return sample


class JaywalkerPreview(CyclistPreview):
    """Reuse preview time/pause rules, with a straight sideways walking path."""
    def start(self, route, position, now, initial_distance=5.0, speed=1.0, match_tolerance=3.0,
              crossing_direction="left_to_right", start_side_distance=3.0, finish_side_distance=3.0):
        if self.state in ("RUNNING", "PAUSED"):
            raise ValueError("Reset the current preview before starting another")
        checked_selection(dict(kind="jaywalker", crossing_direction=crossing_direction))
        sides = crossing_settings(dict(start_side_distance=start_side_distance, finish_side_distance=finish_side_distance))
        now, initial_distance, speed = (number(value, name) for value, name in
            ((now, "ROS time"), (initial_distance, "Crossing distance ahead"), (speed, "Walking speed")))
        if now < 0 or initial_distance <= 0 or speed < 0:
            raise ValueError("Use a positive crossing distance and nonnegative time and walking speed")
        vehicle_s = route.project(position, match_tolerance)
        crossing_s = number(vehicle_s + initial_distance, "Crossing point")
        anchor, route_yaw = route.at(crossing_s)
        length = number(sides["start_side_distance"] + sides["finish_side_distance"], "Crossing length")
        duration = number(length / speed if speed else 0.0, "Crossing duration")
        sign = 1 if crossing_direction == "left_to_right" else -1
        normal = (-math.sin(route_yaw), math.cos(route_yaw))
        start = tuple(number(anchor[k] + sign * sides["start_side_distance"] * normal[k], "Crossing start") for k in (0, 1)) + (anchor[2],)
        finish = tuple(number(anchor[k] - sign * sides["finish_side_distance"] * normal[k], "Crossing finish") for k in (0, 1)) + (anchor[2],)
        # Capture everything only after all geometry and timing checks pass.
        self.route, self.initial_vehicle_s = route, vehicle_s
        self.start_s = self.stop_s = crossing_s
        self.anchor, self.route_yaw, self.normal, self.sign = anchor, route_yaw, normal, sign
        self.start_position, self.finish_position = start, finish
        self.crossing_direction, self.crossing_settings = crossing_direction, sides
        self.speed, self.length, self.stop_time = speed, length, duration
        self.match_tolerance = match_tolerance
        self.elapsed, self.last_time = 0.0, now
        self.state, self.reason = "RUNNING", "PREVIEW ONLY - jaywalker crossing; no vehicle commands"
        self.update(now)

    def update(self, now):
        super(JaywalkerPreview, self).update(now)
        if self.state == "FINISHED":
            self.reason = "Jaywalker reached the far side; no vehicle commands" if self.speed else "Stationary jaywalker preview; no vehicle commands"
        return self.sample()

    def sample(self):
        if self.route is None:
            return None
        travelled = self.length if self.speed and self.elapsed >= self.stop_time else min(self.length, self.speed * self.elapsed)
        offset = self.sign * (self.crossing_settings["start_side_distance"] - travelled)
        xyz = tuple(number(self.anchor[k] + offset * self.normal[k], "Jaywalker position") for k in (0, 1)) + (self.anchor[2],)
        moving = self.speed if self.state == "RUNNING" else 0.0
        phase = "STATIONARY" if not self.speed else "STOPPED" if travelled >= self.length else "MOVING"
        return dict(position=xyz, yaw=self.route_yaw - self.sign * math.pi / 2,
            scenario_kind="jaywalker", actor_type="pedestrian", phase=phase,
            speed_mps=moving, profile_speed_mps=self.speed if travelled < self.length else 0.0,
            elapsed_s=self.elapsed, route_distance_m=self.start_s, lateral_offset_m=offset,
            distance_crossed_m=travelled, crossing_progress=travelled / self.length,
            crossing_direction=self.crossing_direction)


def start_preview(selection, route, position, now, settings, crossing=None):
    selected = checked_selection(selection)
    if selected["kind"] != "jaywalker":
        if crossing is not None:
            raise ValueError("Crossing side distances apply only to the jaywalker")
        model = ScenarioCyclistPreview(selected["kind"])
        model.start(route, position, now, **{key: value for key, value in settings.items() if key != "route_index"})
    else:
        sides = crossing_settings(CROSSING_DEFAULTS if crossing is None else crossing)
        model = JaywalkerPreview()
        model.start(route, position, now, initial_distance=settings["initial_distance"], speed=settings["speed"],
            match_tolerance=settings["match_tolerance"], crossing_direction=selected["crossing_direction"], **sides)
    return model


def predicted_points(model):
    if isinstance(model, JaywalkerPreview):
        return [model.start_position, model.anchor, model.finish_position] if model.speed else [model.start_position]
    return model.route.between(model.start_s, model.stop_s)
