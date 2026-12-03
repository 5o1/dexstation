"""Validate the delivered posture library with NumPy and the standard library."""

import hashlib
import json
import math
from pathlib import Path
import re
import unittest

import numpy as np

from test_free_postures_model import MODEL, PROFILE


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "src/dexstation/task_plugins/xbox_gamepad_v3_4/assets"
STATION = json.loads((ROOT / "src/dexstation/examples/ar5_g20/motion_assets/station.json").read_text())
HOME_FIXTURE = ROOT / "tests/fixtures/free_postures/arm_home.json"
PENDING = {"status": "pending", "neutral": None, "postures": [], "switch_s": {}, "paths": {}}
FINGERS = {"thumb": 4, "index": 3, "middle": 3, "ring": 3, "pinky": 3}
MODELS = {"direct-joint", "via-joint", "legacy-retreat-descend", "via-neutral"}
# Ruling 30 froze this pre-amendment publication while the new reader is reviewed.
FROZEN_LEGACY_SHA256 = "2802e489bd2101df32299d7d53819d90f32823235a79086078262e5eea903e6d"


class FreePostureSchemaTests(unittest.TestCase):
    def number(self, value):
        self.assertIn(type(value), (int, float))
        self.assertTrue(math.isfinite(value))

    def vector(self, numbers, length):
        self.assertIsInstance(numbers, list)
        self.assertEqual(len(numbers), length)
        for x in numbers:
            self.number(x)

    def required(self, side):
        return {
            (state.control, state.label)
            for controls in MODEL.FAMILIES[side].values()
            for control in controls
            for state in MODEL.control_states(control, PROFILE)
        }

    def check_paths(self, side, arm_vectors, neutral, switches, paths, home, motion, *, allow_legacy_switch=False):
        keys = set(arm_vectors)
        self.assertEqual(set(paths), keys | {"home"})
        self.assertEqual(set(switches), keys | {"home"})
        for start in keys | {"home"}:
            expected = {neutral} if start == "home" else keys
            self.assertEqual(set(paths[start]), expected)
            self.assertEqual(set(switches[start]), expected)
            for end in expected:
                entry = paths[start][end]
                fields = {"model", "waypoints", "duration_s", "finger_handoff"}
                if start == "home":
                    fields.update({"fingers_first", "held_rest"})
                    self.assertIs(entry.get("fingers_first"), True)
                    self.assertEqual(entry.get("held_rest"), neutral)
                elif "held_rest" in entry:
                    fields.add("held_rest")
                    self.assertEqual(entry["held_rest"], start)
                if not allow_legacy_switch or "switch_model" in entry:
                    fields.add("switch_model")
                self.assertEqual(set(entry), fields)
                handoff = entry["finger_handoff"]
                self.assertEqual(set(handoff), {"model", "at", "certified", "minimum_mm"})
                self.assertEqual(handoff["model"], "joint-linear")
                self.assertEqual(handoff["at"], "home arm_q" if start == "home" else "to-posture arm_q")
                self.assertIs(handoff["certified"], True)
                self.check_handoff_minimum(handoff["minimum_mm"])
                self.assertIn(entry["model"], MODELS)
                waypoints = entry["waypoints"]
                self.assertIsInstance(waypoints, list)
                self.assertGreaterEqual(len(waypoints), 2)
                for q in waypoints:
                    self.vector(q, 7)
                origin = home[side] if start == "home" else arm_vectors[start]
                np.testing.assert_allclose(waypoints[0], origin, atol=1e-12, rtol=0)
                self.assertEqual(waypoints[-1], arm_vectors[end])
                self.number(entry["duration_s"])
                self.assertGreaterEqual(entry["duration_s"], 0)
                self.assertAlmostEqual(entry["duration_s"], MODEL.path_duration(waypoints, motion), places=10)
                switch = switches[start][end]
                self.number(switch)
                if "switch_model" in entry:
                    self.check_switch_model(entry["switch_model"], switch, entry["duration_s"], motion)
                else:
                    self.assertAlmostEqual(switch, entry["duration_s"] + motion["settle_s"], places=10)
                if start != "home":
                    self.assertEqual(paths[end][start]["waypoints"], waypoints[::-1])
                    self.assertEqual(paths[end][start]["model"], entry["model"])
                if entry["model"] == "via-neutral":
                    self.assertNotIn(start, {"home", neutral, end})
                    self.assertNotEqual(end, neutral)
                    first, second = paths[start][neutral], paths[neutral][end]
                    self.assertNotEqual(first["model"], "via-neutral")
                    self.assertNotEqual(second["model"], "via-neutral")
                    self.assertEqual(waypoints, first["waypoints"] + second["waypoints"][1:])
                    self.assertAlmostEqual(entry["duration_s"], first["duration_s"] + second["duration_s"], places=10)

    def check_switch_model(self, report, switch, duration, motion):
        fields = {
            "model", "model_commit", "trajectory_sha256", "physics_step_s", "command_hz",
            "deadband_deg", "motion_tolerance_deg", "dwell_s", "require_target_deadband", "skip_writer_held",
            "start_tick", "arrival_tick", "stable_from_tick", "ready_tick", "writer_accepted_changes",
            "last_writer_change_tick", "max_stream_excursion_deg", "terminal_state", "target_error_deg",
        }
        if report["writer_accepted_changes"] == 0:
            fields.add("writer_held_precondition")
        self.assertEqual(set(report), fields)
        self.assertEqual(report["model"], "declared-drive-readiness")
        self.assertRegex(report["model_commit"], "^[0-9a-f]{40}$")
        self.assertRegex(report["trajectory_sha256"], "^[0-9a-f]{64}$")
        for field in ("physics_step_s", "deadband_deg", "motion_tolerance_deg", "dwell_s",
                      "max_stream_excursion_deg", "target_error_deg"):
            self.number(report[field])
            self.assertGreaterEqual(report[field], 0)
        for field in ("command_hz", "start_tick", "arrival_tick", "ready_tick", "writer_accepted_changes"):
            self.assertIs(type(report[field]), int)
            self.assertGreaterEqual(report[field], 0)
        self.assertIs(report["require_target_deadband"], False)
        self.assertIs(report["skip_writer_held"], True)
        self.assertEqual(report["motion_tolerance_deg"], 0.1)
        self.assertEqual(report["deadband_deg"], STATION["arm"]["deadband_deg"])
        self.assertEqual(report["dwell_s"], motion["settle_s"])
        self.assertEqual(report["command_hz"], PROFILE["population"]["control_hz"]["value"])
        self.assertLessEqual(report["target_error_deg"], report["deadband_deg"])
        dt = report["physics_step_s"]
        self.assertEqual(dt, STATION["control_dt_s"])
        start, arrival, ready = (report[key] for key in ("start_tick", "arrival_tick", "ready_tick"))
        stream = (arrival - start) * dt
        self.assertGreaterEqual(stream + 1e-10, duration)
        self.assertLessEqual(stream - duration, 1 / report["command_hz"] + dt)
        last = report["last_writer_change_tick"]
        if not report["writer_accepted_changes"]:
            self.assertEqual(report["terminal_state"], "writer-held")
            self.assertLess(report["max_stream_excursion_deg"], report["deadband_deg"])
            self.assertIsNone(last)
            self.assertIsNone(report["stable_from_tick"])
            self.assertEqual(start, ready)
            self.assertEqual(report["writer_held_precondition"], {
                "min_origin_still_s": report["dwell_s"],
                "max_target_error_deg": report["deadband_deg"],
            })
        else:
            self.assertEqual(report["terminal_state"], "ready")
            self.assertIs(type(last), int)
            self.assertLessEqual(start, last)
            self.assertLessEqual(last, arrival)
            stable = report["stable_from_tick"]
            self.assertIs(type(stable), int)
            self.assertGreater(stable, last)
            self.assertGreaterEqual((ready - stable) * dt + 1e-10, report["dwell_s"])
        self.assertAlmostEqual(switch, MODEL.switch_model_cost(report), places=10)

    def check_handoff_minimum(self, minima):
        self.assertTrue({"environment", "false_press", "rest_controls"} <= minima.keys())
        for minimum in minima.values():
            self.number(minimum)
            self.assertGreaterEqual(minimum, 0)
        self.assertGreater(minima["false_press"], 0)

    def check_handoff_receipts(self, paths, postures, neutral):
        rest = {p["id"]: p["approach"]["away_fingers"] for p in postures}
        for posture in postures:
            id_ = posture["id"]
            checks = posture["checks"]
            trials = checks["native_handoffs"]
            self.assertEqual(set(trials), {start for start, ends in paths.items() if id_ in ends})
            for result in trials.values():
                self.assertIs(result["passed"], True)
                self.assertEqual(result["after_hold_ticks"], 1000)
                self.assertEqual(result["contact_pairs"], [])
                self.assertEqual(len(result["signal_max"]), 32)
                self.assertRegex(result["predictions_sha256"], "^[0-9a-f]{64}$")
                maximum = result["measured_max_abs_deflection_deg"]
                self.vector(maximum, 7)
                for joint in maximum:
                    self.assertGreaterEqual(joint, 0)
                    self.assertLessEqual(joint, 0.5)
            for origin in trials.keys() & rest.keys():
                if rest[origin] == rest[id_]:
                    handoff = paths[origin][id_]["finger_handoff"]["minimum_mm"]
                    for endpoint in (origin, id_):
                        reference = paths[endpoint][endpoint]["finger_handoff"]["minimum_mm"]
                        for key, value in handoff.items():
                            self.assertLessEqual(value, reference[key])
            if id_ == neutral:
                startup = checks["startup_arm_proof"]
                self.assertIs(startup["certified"], True)
                self.check_handoff_minimum(startup["minimum_mm"])

    def check_arm_transits(self, paths, postures, neutral):
        for posture in postures:
            id_ = posture["id"]
            evidence = posture["checks"]["arm_transits"]
            self.assertEqual(set(evidence), {start for start, ends in paths.items() if id_ in ends})
            for origin, result in evidence.items():
                held = neutral if origin == "home" else origin
                self.assertEqual(paths[origin][id_]["held_rest"], held)
                native = result["native"]
                self.assertIs(native["passed"], True)
                self.assertEqual(native["held_rest"], held)
                self.assertEqual(native["contact_pairs"], {"before_arm": [], "transit": [], "settle": []})
                self.assertRegex(native["predictions_sha256"], "^[0-9a-f]{64}$")
                for key in ("command_tracking_max_deg", "drive_tracking_max_deg"):
                    self.vector(native[key], 7)
                    self.assertGreaterEqual(min(native[key]), 0)
                self.assertTrue(result["geometry"])
                for proof in result["geometry"]:
                    self.assertIs(proof["certified"], True)
                    self.assertEqual(proof["required_arm_separation_mm"], 1000 * MODEL.ARM_TRANSIT_CLEARANCE_M)
                    self.check_handoff_minimum(proof["minimum_mm"])
                    for key in ("environment", "rest_controls"):
                        self.assertGreaterEqual(proof["minimum_mm"][key], proof["required_arm_separation_mm"])

    def check_reach(self, entry, arm_q, away):
        self.assertEqual(set(entry), {
            "control", "state", "finger", "contact", "contact_point", "contact_normal",
            "finger_q", "ik_error_mm", "clearance_mm", "false_press_margin_mm", "force_ok", "force_note",
            "path",
        })
        MODEL.parse_state(entry["control"], entry["state"], PROFILE)
        self.assertIn(entry["finger"], FINGERS)
        self.assertIn(entry["contact"], {"pad", "tip", "side"})
        self.vector(entry["contact_point"], 3)
        self.vector(entry["contact_normal"], 3)
        self.assertAlmostEqual(np.linalg.norm(entry["contact_normal"]), 1, places=9)
        self.vector(entry["finger_q"], FINGERS[entry["finger"]])
        for name in ("ik_error_mm", "clearance_mm", "false_press_margin_mm"):
            self.number(entry[name])
            self.assertGreaterEqual(entry[name], 0)
        self.assertLessEqual(entry["ik_error_mm"], 0.5)
        self.assertIs(entry["force_ok"], True)
        self.assertTrue(entry["force_note"])
        self.assertIsInstance(entry["force_note"], (str, dict))
        path = entry["path"]
        self.assertEqual(set(path), {"model", "held", "waypoints", "certified", "minimum_mm"})
        self.assertEqual(path["model"], "piecewise-joint-linear")
        self.assertEqual(path["held"], "rest (away_fingers) for all other fingers")
        self.assertIs(path["certified"], True)
        labels = ["rest", "land", "switch", "loaded"] if entry["control"] in {"ls", "rs"} else ["rest", "switch", "loaded"]
        waypoints = path["waypoints"]
        self.assertEqual([w["label"] for w in waypoints], labels)
        for waypoint in waypoints:
            self.assertEqual(set(waypoint), {"label", "arm_q", "finger_q", "control"})
            self.vector(waypoint["arm_q"], 7)
            self.vector(waypoint["finger_q"], FINGERS[entry["finger"]])
            self.assertIsInstance(waypoint["control"], dict)
            for joint, value in waypoint["control"].items():
                self.assertIsInstance(joint, str)
                self.assertTrue(joint)
                self.number(value)
        self.assertEqual(waypoints[0]["arm_q"], arm_q)
        self.assertEqual(waypoints[0]["finger_q"], away[entry["finger"]])
        self.assertEqual(waypoints[0]["control"], {})
        self.assertEqual(set(path["minimum_mm"]), {"environment", "target", "false_press"})
        for minimum in path["minimum_mm"].values():
            self.number(minimum)
            self.assertGreaterEqual(minimum, 0)
        return entry["control"], entry["state"]

    def check_posture(self, name, record, *, train_controls=frozenset()):
        self.assertEqual(set(record), {"id", "arm_q", "hand_in_gamepad", "approach", "reach", "checks"})
        self.assertRegex(record["id"], rf"^{name[0].upper()}(?:0|[1-9][0-9]*)$")
        self.vector(record["arm_q"], 7)
        matrix = record["hand_in_gamepad"]
        self.assertEqual(len(matrix), 4)
        for row in matrix:
            self.vector(row, 4)
        self.assertEqual(matrix[3], [0, 0, 0, 1])
        approach = record["approach"]
        self.assertEqual(set(approach), {"direction", "lift_m", "away_fingers",
                                         "path_clearance_mm", "home_clearance_mm"})
        self.vector(approach["direction"], 3)
        self.assertGreater(np.linalg.norm(approach["direction"]), 0)
        for key in ("lift_m", "path_clearance_mm", "home_clearance_mm"):
            self.number(approach[key])
            self.assertGreaterEqual(approach[key], 0)
        self.assertEqual(set(approach["away_fingers"]), set(FINGERS))
        for finger, length in FINGERS.items():
            self.vector(approach["away_fingers"][finger], length)
        self.assertIsInstance(record["checks"], dict)
        self.check_rest(record["checks"], neutral=record["id"] == name[0].upper() + "0")
        self.assertIsInstance(record["reach"], list)
        reached = {self.check_reach(entry, record["arm_q"], approach["away_fingers"]) for entry in record["reach"]}
        if record["checks"].get("verifier_version", 1) >= 2:
            checks = record["checks"]
            evidence = checks.get("entries", []) + checks.get("alternative_entries", [])
            self.assertEqual({(row["control"], row["state"]) for row in evidence}, reached)
            for row in evidence:
                self.assertGreater(row["finger_path"]["minimum_mm"]["held"], 0)
                self.check_native(row["native_switch"])
                self.check_native(row["native_loaded"])
                if row["control"] in train_controls or "native_train" in row:
                    self.check_native_train(row["native_train"])
                cone = row["contact_cone"]
                angles = cone["angles_deg"]
                self.assertEqual(set(angles), {"command", "switch", "loaded"})
                self.assertAlmostEqual(cone["limit_deg"], math.degrees(math.atan(0.8)) - 0.05)
                self.assertEqual(cone["maximum_deg"], max(angles.values()))
                for angle in angles.values():
                    self.number(angle)
                    self.assertGreaterEqual(angle, 0)
                    self.assertLessEqual(angle, cone["limit_deg"])
        return reached

    def check_rest(self, checks, *, neutral):
        separation = checks["rest_control_separation_mm"]
        self.number(separation)
        self.assertGreaterEqual(separation, 3 if neutral else 0)
        self.number(checks["rest_body_separation_mm"])
        self.assertGreaterEqual(checks["rest_body_separation_mm"], 1.0)
        self.check_native(checks["native_rest"])
        self.assertEqual(checks["native_rest"]["predicted_deflection_deg"], [0.0] * 7)
        maximum = checks["rest_signal_max"]
        self.assertIsInstance(maximum, dict)
        self.assertEqual(len(maximum), 32)
        axes = {"left_x", "left_y", "right_x", "right_y"}
        self.assertTrue(axes <= maximum.keys())
        for channel, value in maximum.items():
            self.assertIsInstance(channel, str)
            self.number(value)
            if channel not in axes:
                self.assertEqual(value, 0)
        radii = checks["rest_signal_radius_max"]
        self.assertEqual(set(radii), {"left_x", "right_x"})
        for radius in radii.values():
            self.number(radius)
            self.assertGreaterEqual(radius, 0)
            self.assertLessEqual(radius, 0.02)
        self.assertTrue(re.fullmatch("[0-9a-f]{64}", checks["rest_signal_prediction_sha256"]))

    def check_native(self, result):
        self.assertIs(result["passed"], True)
        self.assertEqual(result["window_ticks"], 1000)
        self.assertEqual(result["foreign_contact_pairs"], [])
        self.assertEqual(len(result["signal_max"]), 32)
        for name in ("predicted_deflection_deg", "measured_max_abs_deflection_deg", "residual_max_abs_deg"):
            self.vector(result[name], 7)
        for residual in result["residual_max_abs_deg"]:
            self.assertGreaterEqual(residual, 0)
            self.assertLessEqual(residual, 0.5)
        self.assertRegex(result["predictions_sha256"], "^[0-9a-f]{64}$")

    def check_native_train(self, result):
        best = {}
        runs = result["runs"].values()
        for period in PROFILE["read_periods"]["value"]:
            rows = {row["count"]: row for row in runs if row["read_period"] == period}
            self.assertTrue({10, 16} <= rows.keys())
            self.assertEqual(20 in rows, rows[16]["passed"])
            best[period] = max((n for n, row in rows.items() if row["passed"]), default=0)
            for n, row in rows.items():
                self.assertIsInstance(row["passed"], bool)
                self.assertEqual(row["window_s"], 2)
                self.assertRegex(row["predictions_sha256"], "^[0-9a-f]{64}$")
                self.vector(row["arm_drift_max_deg"], 7)
                if row["passed"]:
                    self.assertEqual(len(row["target_rise_ticks"]), n)
                    self.assertEqual(len(row["target_fall_ticks"]), n)
                    self.assertEqual(row["non_target_edges"], {})
                    self.assertEqual(row["non_target_contact_pairs"], [])
        self.assertEqual(result["highest_passing_by_read"], best)
        self.assertEqual(result["highest_passing_count_in_2s"], min(best.values()))

    def check_solver(self, side):
        solver = side["solver"]
        self.assertIn(solver["status"], {"interim", "witness", "optimized"})
        # The historical interim predates the A8 delivery labels.
        if solver["status"] == "interim":
            return
        self.assertEqual(solver.get("coverage"), "partial" if side["uncovered"] else None)
        neutral = solver["neutral"]
        for key in ("neutral_sum_s", "lower_bound_s", "gap_s"):
            self.number(neutral[key])
        self.assertAlmostEqual(neutral["gap_s"], neutral["neutral_sum_s"] - neutral["lower_bound_s"])
        expected = MODEL.relative_gap(neutral["neutral_sum_s"], neutral["lower_bound_s"])
        if expected is None:
            self.assertIsNone(neutral["relative_gap"])
        else:
            self.number(neutral["relative_gap"])
            self.assertAlmostEqual(neutral["relative_gap"], expected)
        costs = [cost for target, cost in side["switch_s"][side["neutral"]].items()
                 if target != side["neutral"]]
        self.assertAlmostEqual(neutral["neutral_sum_s"], sum(costs))
        self.assertAlmostEqual(neutral["max_neutral_to_target_s"], max(costs))
        if solver["status"] == "optimized":
            self.assertIs(solver["target_optimization"]["converged"], True)
            self.assertIs(neutral["converged"], True)
            stage = solver["target_optimization"]["stages"][0]
            self.assertIs(stage["converged"], True)
            self.number(stage["kkt_residual_inf"])
            self.assertIsInstance(stage["active_constraints"], list)

    def check_library(self, document, *, allow_legacy_switch=False):
        self.assertEqual(set(document), {"schema", "source", "scene", "gamepad_root_pose", "motion", "sides"})
        self.assertEqual(document["schema"], "xgp-free-postures-v1")
        source = document["source"]
        self.assertEqual(set(source), {"solver", "commit", "args"})
        self.assertEqual(source["solver"], "scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py")
        self.assertTrue(re.fullmatch("[0-9a-f]{40}", source["commit"]))
        self.assertIsInstance(source["args"], dict)
        args = source["args"]
        train_controls = set()
        if "native_train_sha256" in args:
            press_controls = set(PROFILE["qte_controls"]["value"]) - {"ls", "rs"}
            train_controls = press_controls
            if "native_train_controls" in args:
                scope = args["native_train_controls"]
                self.assertIsInstance(scope, list)
                self.assertTrue(scope)
                train_controls = set(scope)
                self.assertEqual(len(train_controls), len(scope))
                self.assertTrue(train_controls <= press_controls)
        else:
            self.assertNotIn("native_train_controls", args)
        legacy = json.loads((ASSETS / "play_poses.json").read_text())
        for key in ("scene", "gamepad_root_pose"):
            self.assertEqual(document[key], legacy[key])
        self.assertEqual(document["motion"], MODEL.MOTION)
        sides = document["sides"]
        self.assertEqual(set(sides), {"left", "right"})
        self.assertGreaterEqual(sum(value != PENDING for value in sides.values()), 1)
        if sides["left"] == PENDING:
            self.assertIn(sides["right"]["solver"]["status"], {"interim", "witness", "optimized"})
        home = json.loads(HOME_FIXTURE.read_text())
        for name, side in sides.items():
            with self.subTest(side=name):
                if "status" in side:
                    self.assertEqual(side, PENDING)
                    continue
                self.assertEqual(set(side), {"neutral", "postures", "switch_s", "paths", "uncovered", "solver"})
                self.assertIsInstance(side["solver"], dict)
                if "home_finger_phase" in side["solver"]:
                    self.assertIs(side["solver"]["home_finger_phase"]["certified"], True)
                self.assertIsInstance(side["postures"], list)
                arms, coverage = {}, set()
                neutral = name[0].upper() + "0"
                self.assertEqual(side["neutral"], neutral)
                for posture in side["postures"]:
                    id_ = posture["id"]
                    self.assertNotIn(id_, arms)
                    arms[id_] = posture["arm_q"]
                    reached = self.check_posture(name, posture, train_controls=train_controls)
                    if id_ == neutral:
                        self.assertEqual(posture["reach"], [])
                    coverage.update(reached)
                self.assertIn(neutral, arms)
                required = self.required(name)
                self.assertIsInstance(side["uncovered"], list)
                uncovered = set()
                for row in side["uncovered"]:
                    self.assertEqual(set(row), {"control", "state", "reason"})
                    self.assertIsInstance(row["reason"], str)
                    self.assertTrue(row["reason"])
                    key = row["control"], row["state"]
                    self.assertIn(key, required)
                    self.assertNotIn(key, uncovered)
                    uncovered.add(key)
                self.assertTrue(required <= coverage | uncovered, sorted(required - coverage - uncovered))
                self.assertTrue(coverage.isdisjoint(uncovered))
                self.check_paths(name, arms, neutral, side["switch_s"], side["paths"], home, document["motion"],
                                 allow_legacy_switch=allow_legacy_switch)
                self.check_handoff_receipts(side["paths"], side["postures"], neutral)
                if "native_transit_sha256" in source["args"] or any("arm_transits" in p["checks"] for p in side["postures"]):
                    self.check_arm_transits(side["paths"], side["postures"], neutral)
                self.check_solver(side)

    def test_committed_library(self):
        def reject_constant(token):
            self.fail(f"nonfinite JSON number {token}")

        asset = (ASSETS / "free_postures.json").read_bytes()
        self.check_library(json.loads(asset, parse_constant=reject_constant),
                           allow_legacy_switch=hashlib.sha256(asset).hexdigest() == FROZEN_LEGACY_SHA256)

    def test_moving_timing_can_certify_before_the_last_held_command(self):
        report = dict(
            model="declared-drive-readiness", model_commit="a" * 40, trajectory_sha256="b" * 64,
            physics_step_s=STATION["control_dt_s"], command_hz=PROFILE["population"]["control_hz"]["value"],
            deadband_deg=STATION["arm"]["deadband_deg"], motion_tolerance_deg=0.1, dwell_s=0.4,
            require_target_deadband=False, skip_writer_held=True, start_tick=0, arrival_tick=1000,
            stable_from_tick=517, ready_tick=934, writer_accepted_changes=1, last_writer_change_tick=500,
            max_stream_excursion_deg=1.1, terminal_state="ready", target_error_deg=0.1,
        )
        self.check_switch_model(report, 0.934, 1.0, MODEL.MOTION)


if __name__ == "__main__":
    unittest.main()
