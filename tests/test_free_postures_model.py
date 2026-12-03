"""Fast tests for the free-postures arithmetic without station dependencies."""

import importlib.util
import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
MODEL_FILE = ROOT / "scripts/tasks/xbox_gamepad_v3_4/free_postures/model.py"
SPEC = importlib.util.spec_from_file_location("free_postures_model_under_test", MODEL_FILE)
MODEL = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODEL
SPEC.loader.exec_module(MODEL)
PROFILE = json.loads(
    (ROOT / "src/dexstation/task_plugins/xbox_gamepad_v3_4/data/benchmark/profiles/qte-v3.json").read_text()
)


class FreePostureModelTests(unittest.TestCase):
    def test_state_grammar(self):
        self.assertIsNone(MODEL.parse_state("a", "press", PROFILE))
        self.assertIsNone(MODEL.parse_state("lt", "pull", PROFILE))
        self.assertEqual(MODEL.parse_state("rs", "tilt:45:0.75", PROFILE), (45, 0.75))
        self.assertEqual(len(MODEL.control_states("ls", PROFILE)), 24)
        for control, state in (
            ("a", "pull"), ("x", "tilt:0:0.5"), ("lt", "press"), ("ls", "tilt:360:1.0"),
            ("ls", "tilt:0:0.6"), ("ls", "tilt:0:nan"), ("bogus", "press"),
        ):
            with self.subTest(control=control, state=state), self.assertRaises(ValueError):
                MODEL.parse_state(control, state, PROFILE)

    def test_switch_duration_uses_max_norm_per_segment(self):
        degrees = [[0, 0, 0, 0, 0, 0, 0], [10, 20, 0, 0, 0, 0, 0], [40, 15, 0, 0, 0, 0, 0]]
        self.assertAlmostEqual(MODEL.path_duration(np.radians(degrees)), 50 / 30)
        self.assertAlmostEqual(MODEL.path_duration(np.radians(degrees[::-1])), 50 / 30)
        self.assertAlmostEqual(MODEL.path_duration(np.zeros((2, 7))) + MODEL.MOTION["settle_s"], 0.4)

    def test_sweep_bound(self):
        self.assertAlmostEqual(MODEL.sweep_lower(0.8, 1.1, 0.5), 0.7)
        self.assertAlmostEqual(MODEL.sweep_lower(0.8, 1.6, 0.5), 0.8)
        self.assertLess(MODEL.sweep_lower(0.08, 0.09, 0.18), 0)
        self.assertEqual(MODEL.sweep_lower(0, 0, 0), 0)

    def test_false_press_displacement_in_convex_box(self):
        planes = np.vstack((np.eye(3), -np.eye(3)))
        offsets = np.ones(6)
        direction = [0, 0, 1]
        # The last point stays outside through the entire translation.
        hand_points = [[0, 0, -0.5], [0, 0, 0.25], [2, 0, 0]]
        intervals = MODEL.point_inside_interval(hand_points, planes, offsets, direction)
        self.assertEqual(intervals, [(-1.5, 0.5), (-0.75, 1.25)])
        pushed = MODEL.first_clear_displacement(intervals)
        self.assertEqual(pushed, 1.25)
        self.assertLess(0.55 - pushed, 0)
        self.assertEqual(MODEL.first_clear_displacement([(0.2, 0.5)]), 0)

    def test_static_press_reference_and_reserve(self):
        cmd = MODEL.command_depth(0.002, 0.001, 0.4, 0.9, 0.001)
        self.assertAlmostEqual(cmd, 0.0024)
        force, travel = MODEL.switch_reserve(cmd, 0.001, 0.9, 0.001)
        self.assertTrue(math.isclose(force, 0.5))
        self.assertTrue(math.isclose(travel, 0.0005))


if __name__ == "__main__":
    unittest.main()
