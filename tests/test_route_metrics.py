import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.route_metrics import path_errors, summarize
from ugv_route_planning.localization.scan_stability import check_window
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, acquire
from ugv_route_planning.sensors.reference import reference_raycast


class RouteMetricsTests(unittest.TestCase):
    def test_distance_uses_truth_and_switches_plan_after_event(self):
        rows = [dict(stamp_ns=round(step/60*1e9), physx_x_m=0, physx_y_m=y, odom_y_m=9)
                for step, y in enumerate((10, .3, 1.4), 60)]
        events = [dict(action="replanned", stamp_ns=rows[1]["stamp_ns"],
                       waypoints_xy_m=[(0, 1), (2, 1)])]
        result = path_errors(rows, [(0, 0), (2, 0)], events, 62)
        self.assertAlmostEqual(result["path_rmse_m"], math.sqrt(.125))
        self.assertAlmostEqual(result["path_max_m"], .4)
        with self.assertRaises(ValueError):
            path_errors(rows[1:], [(0, 0)], events, 62)

    def test_goal_and_stop_have_separate_denominators(self):
        failed = dict(run="a", passed=False, reached=False, expected="goal_reached", steps=10, field_steps=1)
        stopped = dict(failed, run="b", passed=True, expected="obstacle_stop", field_steps=0)
        stats = summarize([failed, stopped])
        self.assertEqual(stats, dict(runs=2, passed=1, goal_trials=1, goals_reached=0,
                                     stop_trials=1, stops_verified=1, steps=20, field_steps=1))
        with self.assertRaises(ValueError):
            summarize([failed, failed])

    def test_insufficient_range_coverage_is_not_rest(self):
        window = [(i*PERIOD_NS, [None]*BEAMS) for i in range(1, 11)]
        self.assertEqual(check_window(window)["state"], "insufficient")
        with self.assertRaises(ValueError):
            check_window(window[:-1])
        with self.assertRaises(ValueError):
            check_window(window[::-1])

    def test_range_change_without_gyro_or_truth_input(self):
        scene = Scenario.load(ROOT/"assets/agro-field-v1/scenario.json")
        cast = reference_raycast(scene)
        for rate in (0., .005, -.005):
            samples = []
            for i in range(1, 11):
                half = math.radians(rate*i/10)/2
                truth = (*scene.start, 0., 0., 0., math.sin(half), math.cos(half))
                scan = acquire(i*PERIOD_NS, truth, cast)
                samples.append((scan.stamp_ns, scan.ranges_m))
            self.assertEqual(check_window(samples)["state"], "changed" if rate else "stable")
