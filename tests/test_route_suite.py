import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.control.obstacle_response import ObstacleResponse
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.experiments.obstacles import physical_scene
from ugv_route_planning.experiments.route_suite import CASES, scenario_data, validate_pairs
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.local_map import route_margin
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.lidar import PERIOD_NS, acquire
from ugv_route_planning.sensors.reference import reference_raycast


class RouteSuiteTests(unittest.TestCase):
    path = ROOT/"assets/agro-field-v1/scenario.json"

    def test_inflated_path_includes_corners_and_finite_ends(self):
        points = [(0, 0), (0, 0), (3, 0), (3, 4)]
        self.assertAlmostEqual(route_margin(points, (2, 1), 1), 0)
        self.assertAlmostEqual(route_margin(points, (4, -1), 1), math.sqrt(2)-1)
        self.assertAlmostEqual(route_margin(points, (3, 2), 1), -1)
        self.assertAlmostEqual(route_margin(points, (3, 6), 1), 1)
        self.assertAlmostEqual(route_margin(points, (-1, 0), .5), .5)

    def test_start_goal_only_changes(self):
        base = json.loads(self.path.read_text())
        for route in ("east", "west"):
            variant = scenario_data(base, route)
            self.assertEqual(variant["non_traversable"], base["non_traversable"])
            self.assertEqual(variant["robot"], base["robot"])
            self.assertNotEqual(base["spawn_xy_m"], variant["spawn_xy_m"])
            self.assertNotEqual(base["goal_xy_m"], variant["goal_xy_m"])

    def test_obstacle_outside_route_is_remembered_without_braking(self):
        scene = Scenario.load(self.path)
        plan = plan_route(scene)
        for fixture, expected in (("east-side", "mapped"), ("headland", "detected")):
            with self.subTest(fixture=fixture):
                response = ObstacleResponse(scene, .1, Follower(plan.waypoints), "route")
                world = physical_scene(scene, fixture)
                x = 4.1 if expected == "mapped" else 2.45
                scan = acquire(PERIOD_NS, (x, -3, 0, 0, 0, 0, 1), reference_raycast(world))
                for i in range(1, 7):
                    response.observe(i*PERIOD_NS, (x, -3, 0), scan.ranges_m)
                self.assertEqual(len(response.events), 1)
                self.assertEqual(response.events[0]["action"], expected)
                self.assertEqual(response.events[0]["route_margin_m"] > 0, expected == "mapped")
                self.assertEqual(len(response.local_map.updates), 1)
                self.assertEqual(response.braking, expected == "detected")

    def test_pair_validation_rejects_mixed_sources_changed_side_and_missing_run(self):
        records = {c.name: dict(passed=True, field_sha256="f", code_sha256="c",
                               initial_plan_sha256=c.route, odometry_sha256=c.route) for c in CASES}
        validate_pairs(records)
        for key in ("code_sha256", "field_sha256", "initial_plan_sha256", "odometry_sha256"):
            changed = dict(records)
            changed["west-side"] = dict(changed["west-side"], **{key: "modified"})
            with self.assertRaises(ValueError):
                validate_pairs(changed)
        del records["east-always"]
        with self.assertRaises(ValueError):
            validate_pairs(records)
