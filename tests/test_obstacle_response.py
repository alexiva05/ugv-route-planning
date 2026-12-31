import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.control.obstacle_response import ObstacleResponse
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.drive import MotionCommand, ZERO_MOTION
from ugv_route_planning.experiments.obstacles import physical_scene
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.local_map import LocalMap, clusters
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, acquire
from ugv_route_planning.sensors.reference import reference_raycast


class ResponseTests(unittest.TestCase):
    scenario = Scenario.load(ROOT/"assets/agro-field-v1/scenario.json")

    @classmethod
    def setUpClass(cls):
        cls.plan = plan_route(cls.scenario)

    def test_wrap_and_depth_discontinuity(self):
        points = [(1, 0), (1, .05), (2, 0), None, (1, -.05)]
        self.assertEqual(clusters(points, .1), [[points[-1], *points[:2]], [(2, 0)]])

    def test_missing_frame_or_out_of_range(self):
        local = LocalMap(self.scenario)
        local.observe(PERIOD_NS, (0, 0, 0), [None]*BEAMS)
        with self.assertRaises(ValueError):
            local.observe(3*PERIOD_NS, (0, 0, 0), [None]*BEAMS)
        for ranges in ([None], [math.nan]*BEAMS, [50]*BEAMS):
            with self.assertRaises(ValueError):
                LocalMap(self.scenario).observe(PERIOD_NS, (0, 0, 0), ranges)

    def detect(self, fixture, x, mode="replan"):
        ctrl = ObstacleResponse(self.scenario, self.plan.resolution, Follower(self.plan.waypoints), mode)
        pose = x, -3, 0
        world = physical_scene(self.scenario, fixture)
        scan = acquire(PERIOD_NS, (x, -3, 0, 0, 0, 0, 1), reference_raycast(world))
        for i in range(1, 4):
            self.assertFalse(ctrl.braking)
            ctrl.observe(i * PERIOD_NS, pose, scan.ranges_m)
        if fixture == "clear":
            self.assertEqual(ctrl.events, [])
            self.assertFalse(ctrl.braking)
            return ctrl
        self.assertTrue(ctrl.braking)
        self.assertNotIn(world.obstacles[-1], ctrl.local_map.scenario.obstacles)
        detected = ctrl.local_map.updates[0]
        self.assertGreaterEqual(detected.radius, math.dist(detected.center, world.obstacles[-1].center)
                                + world.obstacles[-1].radius)
        self.assertEqual(ctrl.target(3*PERIOD_NS, pose, MotionCommand(.2, 0)), ZERO_MOTION)
        self.assertTrue(ctrl.braking)
        self.assertEqual(ctrl.target(4*PERIOD_NS, pose, ZERO_MOTION), ZERO_MOTION)
        self.assertFalse(ctrl.braking)
        return ctrl

    def test_known_map_keeps_route(self):
        self.assertEqual(self.detect("clear", 2.45).follower.waypoints, self.plan.waypoints)

    def test_stop_only(self):
        ctrl = self.detect("headland", 2.45, "stop")
        self.assertEqual(ctrl.status, "obstacle_stop")
        self.assertEqual(ctrl.follower.waypoints, self.plan.waypoints)

    def test_replan_from_off_grid_pose_with_clearance(self):
        ctrl = self.detect("headland", 2.45)
        self.assertIsNone(ctrl.status)
        route = ctrl.follower.waypoints
        self.assertNotEqual(route, self.plan.waypoints)
        self.assertEqual(route[-1], self.scenario.goal)
        self.assertEqual(ctrl.events[-1]["action"], "replanned")
        world = physical_scene(self.scenario, "headland")
        for a, b in zip(route, route[1:]):
            self.assertGreaterEqual(world.cardinal_clearance(a, b), world.plan_radius)

    def test_dead_end_stops_instead_of_resuming(self):
        ctrl = self.detect("blocked", -2.31)
        self.assertEqual(ctrl.status, "no_path")
        self.assertEqual(ctrl.target(5*PERIOD_NS, (-2.31,-3,0), ZERO_MOTION), ZERO_MOTION)
