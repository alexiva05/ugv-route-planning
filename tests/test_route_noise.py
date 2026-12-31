import math
import random
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.route_suite import (
    NOISE_CASES, NOISE_SEEDS, check_noise, noise_summary,
)
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.scenario import Obstacle, Scenario


class NoiseTests(unittest.TestCase):
    def setUp(self):
        self.records = {}
        for case in NOISE_CASES:
            value = 0 if case.noise_seed is None else case.noise_seed - 41
            self.records[case.name] = dict(
                run=case.name, route=case.route, noise_seed=case.noise_seed, passed=True,
                initial_plan_sha256=case.route, field_sha256="field", code_sha256="code",
                settings=dict(fixture=case.fixture), goal_error_m=value, odometry_rmse_m=.02,
                min_clearance_m=.1, travelled_m=12, elapsed_s=150, estimated_bias_deg_s=.1,
                switches=[{}], switches_outside=0, field_steps=0)

    def test_sweep_keeps_controls_separate_and_counts_failures(self):
        self.assertEqual(len(self.records), 2*(len(NOISE_SEEDS)+1))
        self.records["east-turn-42"].update(passed=False, field_steps=7, switches_outside=1)
        result = noise_summary(self.records)
        east = result["east"]
        self.assertEqual((east["passed"], result["west"]["passed"]), (4, 5))
        self.assertEqual((east["field_steps"], east["switches_outside"], east["switches"]), (7, 1, 5))
        metric = east["metrics"]["goal_error_m"]
        self.assertEqual(metric["mean_delta"], 3)
        self.assertAlmostEqual(metric["sample_sd"], math.sqrt(2.5))

    def test_missing_duplicate_or_mixed_runs_rejected(self):
        for key, value in (("settings", {}), ("code_sha256", "different"), ("noise_seed", 43),
                           ("run", "west-turn"), ("initial_plan_sha256", "west")):
            records = self.records.copy()
            records["east-turn-42"] = dict(records["east-turn-42"], **{key: value})
            with self.subTest(key=key), self.assertRaises(ValueError):
                noise_summary(records)
        del self.records["east-turn-42"]
        with self.assertRaises(ValueError):
            noise_summary(self.records)

    def test_calibration_window_checks_every_draw(self):
        rng = random.Random(0)
        control = [i/1000 for i in range(60)]
        values = [x + math.radians(rng.gauss(0, .005)) for x in control]
        check_noise(control, values, 0)
        for window, seed in ((values, 42), (values[:-1], 0), (values[:-1] + [0], 0)):
            with self.assertRaises(ValueError):
                check_noise(control, window, seed)

    def test_west_detour_grid_threshold(self):
        # Observed disks from noise-v1-eslskv17, west control and seed 43.
        # Hold the anchor and heading fixed to isolate the map update.
        path = Path(__file__).resolve().parents[1]/"assets/agro-field-v1/scenario.json"
        base = replace(Scenario.load(path), start=(-2.1, 0), yaw=math.pi, goal=(-1, 3))
        for center, radius, y in (
            ((-3.885823554, 1.379780381), .277799121, 1.2),
            ((-3.885517843, 1.379316250), .277299840, 1.3),
        ):
            disk = Obstacle("Observed_1", "circle", center, radius=radius)
            scene = replace(base, obstacles=(*base.obstacles, disk))
            margin = scene.center_clearance((-5.1, 1.3)) - scene.plan_radius
            self.assertLess(abs(margin), .001)
            self.assertEqual(margin > 0, y == 1.3)
            plan = plan_route(scene)
            self.assertEqual(plan.waypoints[2:4], ((-5.1, y), (-5.2, y)))
            self.assertAlmostEqual(plan.length, 10.3)
            self.assertGreaterEqual(plan.min_center_clearance, scene.plan_radius)
