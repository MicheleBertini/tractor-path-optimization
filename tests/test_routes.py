"""Regression tests for the one-hectare demonstration."""

import math
import unittest
from dataclasses import replace
from main import scenario, baseline_path
from src.optimization import build_optimized_path, evaluate_solution, optimize_headland
from src.forward_exit import exit_start
from src.state import OperatingMode
from src.validation import audit_path, passed


class Routes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.field, cls.tractor = scenario()
        cls.h, cls.fuel, cls.path = optimize_headland(cls.field, cls.tractor)
        cls.metrics = evaluate_solution(cls.path, cls.field, cls.tractor)

    def test_baseline(self):
        f, t = self.field, self.tractor
        original = baseline_path(f, t)
        metrics = evaluate_solution(original, f, t)
        self.assertTrue(metrics["feasible"])
        self.assertTrue(passed(audit_path(f, t, original, t.turning_radius)))
        self.assertAlmostEqual(metrics["fuel"], 23.4092, places=4)
        self.assertAlmostEqual(metrics["distance"], 4789.0733, places=4)

    def test_grid(self):
        self.assertEqual(self.h, 12.5)
        self.assertAlmostEqual(self.fuel, 21.4864, places=4)
        self.assertAlmostEqual(self.metrics["distance"], 3713.8048, places=4)
        self.assertAlmostEqual(self.metrics["time"], 45.6780, places=4)

    def test_smaller_headland_fails(self):
        f, t = self.field, self.tractor
        self.assertFalse(
            evaluate_solution(build_optimized_path(f, t, 12), f, t)["feasible"]
        )

    def test_coverage(self):
        self.assertTrue(self.metrics["feasible"])
        self.assertAlmostEqual(self.metrics["coverage"], 100)
        self.assertEqual(self.metrics["violations"], 0)

    def test_gate(self):
        i = exit_start(self.field, self.tractor, self.path)
        self.assertLess(i, len(self.path) - 1)
        self.assertEqual(self.path[0].position, self.field.entrance)
        self.assertEqual(self.path[-1].position, self.field.entrance)
        for state in self.path[i:]:
            self.assertGreater(state.speed, 0)
            self.assertAlmostEqual(state.angle, -math.pi / 2)
            self.assertFalse(state.plow_active)

    def test_gate_disallows_reverse(self):
        path = self.path[:-1] + [
            replace(self.path[-1], mode=OperatingMode.REVERSING, speed=-0.8)
        ]
        self.assertEqual(exit_start(self.field, self.tractor, path), len(path))

    def test_stopped_segment(self):
        a, b = self.path[:2]
        report = audit_path(self.field, self.tractor, [replace(a, speed=0), b])
        self.assertFalse(passed(report))
