"""Scenario definitions and request checks. New previews stay separate from live control."""
import json
import os
import sys
import types
import unittest

import test_cyclist_preview as preview_tests

sys.path.insert(0, os.path.join(preview_tests.PACKAGE, "src"))
from road_user_scenarios import (scenario_catalog, default_selection, checked_selection,
                                checked_request_selection)


class DefinitionTests(unittest.TestCase):
    def test_cyclists_are_ahead_and_only_jaywalker_crosses_with_suggested_variants(self):
        entries = {item["kind"]: item for item in scenario_catalog()["scenarios"]}
        self.assertEqual({key: value["suggested_variant"] for key, value in entries.items()},
                         dict(following_cyclist="late", approaching_cyclist="early", jaywalker="late"))
        for kind in ("following_cyclist", "approaching_cyclist"):
            self.assertEqual(entries[kind]["movement"], "along_route")
            self.assertFalse(entries[kind]["crossing_direction_editable"])
            self.assertIn("same direction", entries[kind]["description"])
        self.assertEqual(entries["jaywalker"]["movement"], "cross_route")
        self.assertTrue(entries["jaywalker"]["crossing_direction_editable"])
        for kind in ("approaching_cyclist", "jaywalker"):
            self.assertTrue(entries[kind]["preview_supported"])
            self.assertTrue(entries[kind]["response_supported"])
            self.assertTrue(entries[kind]["live_supported"])
            self.assertEqual(entries[kind]["unavailable_reason"], "")

    def test_direction_reference_is_route_heading_not_screen_or_start_heading(self):
        catalog = scenario_catalog()
        self.assertEqual(catalog["crossing_direction_reference"], "route_forward_at_crossing")
        self.assertEqual([item["value"] for item in catalog["crossing_directions"]], ["left_to_right", "right_to_left"])
        self.assertEqual(catalog["default_crossing_direction"], "left_to_right")

    def test_catalog_and_selection_are_copies_not_shared_panel_settings(self):
        catalog = scenario_catalog()
        catalog["scenarios"][0]["suggested_variant"] = "early"
        catalog["crossing_directions"][0]["label"] = "Changed"
        self.assertEqual(scenario_catalog()["scenarios"][0]["suggested_variant"], "late")
        self.assertEqual(scenario_catalog()["crossing_directions"][0]["label"], "Left to right")
        original = dict(kind="jaywalker", crossing_direction="right_to_left")
        edited = checked_selection(original)
        edited["crossing_direction"] = "left_to_right"
        self.assertEqual(original["crossing_direction"], "right_to_left")

    def test_crossing_direction_is_editable_only_for_jaywalker(self):
        for direction in ("left_to_right", "right_to_left"):
            value = dict(kind="jaywalker", crossing_direction=direction)
            self.assertEqual(checked_selection(value), value)
        for kind in ("following_cyclist", "approaching_cyclist"):
            value = dict(kind=kind, crossing_direction=None)
            self.assertEqual(checked_selection(value), value)
            for direction in ("left_to_right", "right_to_left"):
                with self.assertRaises(ValueError):
                    checked_selection(dict(kind=kind, crossing_direction=direction))

    def test_missing_unknown_or_inconsistent_selections_are_rejected(self):
        for value in (None, [], True, {}, dict(kind="jaywalker"),
                      dict(kind="other", crossing_direction="left_to_right"),
                      dict(kind="following_cyclist", crossing_direction="left_to_right"),
                      dict(kind="jaywalker", crossing_direction=None),
                      dict(kind="approaching_cyclist", crossing_direction=True),
                      dict(kind=[], crossing_direction="left_to_right"),
                      dict(kind="jaywalker", crossing_direction="screen_left"),
                      dict(kind="jaywalker", crossing_direction="left_to_right", variant="late")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                checked_selection(value)

    def test_legacy_requests_keep_following_and_do_not_gain_a_new_braking_variant(self):
        request = dict(action="start", response_settings=dict(variant="normal"))
        self.assertEqual(checked_request_selection(request, "start", "preview"), default_selection())
        self.assertEqual(request, dict(action="start", response_settings=dict(variant="normal")))
        self.assertEqual(checked_request_selection(dict(scenario=default_selection()), "activate", "live"), default_selection())

    def test_new_scenario_choices_are_preserved_for_preview_and_live(self):
        for mode, action in (("preview", "start"), ("live", "activate")):
            for selected in (dict(kind="approaching_cyclist", crossing_direction=None),
                             dict(kind="jaywalker", crossing_direction="left_to_right"),
                             dict(kind="jaywalker", crossing_direction="right_to_left")):
                self.assertEqual(checked_request_selection(dict(scenario=selected), action, mode), selected)

    def test_controls_cannot_replace_the_scenario_even_with_a_valid_selection(self):
        for action in ("pause", "resume", "reset", "clear"):
            with self.assertRaises(ValueError):
                checked_request_selection(dict(scenario=default_selection()), action, "preview")

    def test_catalog_uses_only_json_values_and_helper_is_installed(self):
        catalog = scenario_catalog()
        self.assertEqual(json.loads(json.dumps(catalog, allow_nan=False)), catalog)
        with open(os.path.join(preview_tests.PACKAGE, "CMakeLists.txt")) as source:
            cmake = source.read()
        self.assertIn("install(FILES src/road_user_scenarios.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})", cmake)
        self.assertRegex(cmake, r"foreach\(helper\b[^)]*\broad_user_scenarios\b[^)]*\)")


class PreviewRequestTests(unittest.TestCase):
    def setUp(self):
        self.fixture = preview_tests.NodeTests("test_only_visualization_publishers_and_preview_services_exist")
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.fixture.ready()
        self.node = self.fixture.node

    def request(self, action="start", selection=None, include_selection=True, ident="a" * 32):
        data = dict(schema_version=1, request_id=ident, boot_id=self.node.boot_id,
                    request_token=self.node.request_token, action=action)
        if action == "start":
            data.update(settings=self.node.read_defaults())
            if selection is None or selection["kind"] == "following_cyclist":
                data["response_settings"] = self.node.read_response_defaults()
        if include_selection:
            data["scenario"] = selection
        self.node.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        return json.loads(self.node.reply_pub.publish.call_args.args[0].data)

    def test_explicit_following_is_captured_without_forcing_the_suggested_late_variant(self):
        self.assertTrue(self.request(selection=default_selection())["success"])
        status = self.fixture.status()
        self.assertEqual(status["applied_scenario"], default_selection())
        self.assertEqual(status["response"]["settings"]["variant"], "normal")
        self.assertEqual(status["scenario_catalog"], scenario_catalog())
        self.assertTrue(self.request("reset", include_selection=False, ident="b" * 32)["success"])
        self.assertIsNone(self.fixture.status()["applied_scenario"])

    def test_cyclist_ahead_preview_uses_the_shared_vehicle_response(self):
        reply = self.request(selection=dict(kind="approaching_cyclist", crossing_direction=None))
        self.assertTrue(reply["success"])
        self.assertEqual(self.node.model.state, "RUNNING")
        self.assertEqual(self.node.applied_scenario["kind"], "approaching_cyclist")
        self.assertEqual(self.node.response.settings["variant"], "normal")
        self.assertEqual(self.node.response.state, "WAITING_FOR_INPUTS")

    def test_old_crossing_cyclist_settings_are_rejected_instead_of_reinterpreted(self):
        reply = self.request(selection=dict(kind="approaching_cyclist", crossing_direction="right_to_left"))
        self.assertFalse(reply["success"])
        self.assertIn("do not use a crossing direction", reply["message"])
        self.assertEqual(self.node.model.state, "EMPTY")

    def test_rejected_new_scenario_does_not_reset_or_replace_running_preview(self):
        self.assertTrue(self.request(include_selection=False)["success"])
        model, preview_id = self.node.model, self.node.preview_id
        reply = self.request(selection=dict(kind="jaywalker", crossing_direction="left_to_right"), ident="b" * 32)
        self.assertFalse(reply["success"])
        self.assertIs(self.node.model, model)
        self.assertEqual(self.node.preview_id, preview_id)
        self.assertEqual(self.node.model.state, "RUNNING")


if __name__ == "__main__":
    unittest.main()
