"""Scenario choices and checks only. No movement, ROS or vehicle commands."""
import copy


SCENARIO_KINDS = ("following_cyclist", "approaching_cyclist", "jaywalker")
CROSSING_DIRECTIONS = ("left_to_right", "right_to_left")
DIRECTION_REFERENCE = "route_forward_at_crossing"

_DEFINITIONS = (
    dict(kind="following_cyclist", label="Following cyclist", movement="along_route",
         suggested_variant="late", crossing_direction_editable=False,
         preview_supported=True, response_supported=True, live_supported=True, unavailable_reason="",
         description="Cyclist ahead moving in the same direction as the vehicle."),
    dict(kind="approaching_cyclist", label="Approaching cyclist", movement="along_route",
         suggested_variant="early", crossing_direction_editable=False,
         preview_supported=True, response_supported=True, live_supported=True, unavailable_reason="",
         description="Cyclist in front of the car moving in the same direction. Suggested fault: the car starts slowing too early."),
    dict(kind="jaywalker", label="Jaywalker", movement="cross_route",
         suggested_variant="late", crossing_direction_editable=True,
         preview_supported=True, response_supported=True, live_supported=True, unavailable_reason="",
         description="Pedestrian crosses the route in the selected direction."),
)


def scenario_catalog():
    # Return copies so editing a draft cannot change another panel's definitions.
    return dict(schema_version=1, default_kind="following_cyclist",
        default_crossing_direction="left_to_right",
        crossing_direction_reference=DIRECTION_REFERENCE,
        direction_description="Left/right follow the route's forward direction at the crossing point, not the RViz screen.",
        crossing_directions=[dict(value="left_to_right", label="Left to right"),
                             dict(value="right_to_left", label="Right to left")],
        scenarios=copy.deepcopy(list(_DEFINITIONS)))


def default_selection():
    return dict(kind="following_cyclist", crossing_direction=None)


def checked_selection(values):
    if not isinstance(values, dict) or set(values) != {"kind", "crossing_direction"}:
        raise ValueError("Provide the scenario kind and crossing direction, with no extra fields")
    kind, direction = values["kind"], values["crossing_direction"]
    if kind not in SCENARIO_KINDS:
        raise ValueError("Choose following cyclist, approaching cyclist or jaywalker")
    if kind != "jaywalker":
        if direction is not None:
            raise ValueError("Cyclist scenarios do not use a crossing direction; use null")
    elif direction not in CROSSING_DIRECTIONS:
        raise ValueError("Choose left_to_right or right_to_left for the crossing")
    return dict(kind=kind, crossing_direction=direction)


def checked_request_selection(request, action, mode):
    """Keep old following requests working; never substitute it for another scenario."""
    if "scenario" not in request:
        return default_selection()
    if action not in ("start", "activate"):
        raise ValueError("Scenario settings are accepted only with Start or Activate")
    selected = checked_selection(request["scenario"])
    if mode not in ("preview", "live"):
        raise ValueError("Unknown scenario mode")
    definition = next(item for item in _DEFINITIONS if item["kind"] == selected["kind"])
    if not definition[mode + "_supported"]:
        raise ValueError(definition["label"] + ": " + definition["unavailable_reason"] + " No test was started.")
    return selected
