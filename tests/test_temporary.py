import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.control.obstacle_response import ObstacleResponse
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.drive import MotionCommand, ZERO_MOTION
from ugv_route_planning.experiments.obstacles import physical_scene
from ugv_route_planning.planning.local_map import visible_free_beams
from ugv_route_planning.planning.scenario import Obstacle, Scenario
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, acquire
from ugv_route_planning.sensors.reference import reference_raycast


class WaitTests(unittest.TestCase):
    def setUp(self):
        self.base = Scenario.load(ROOT/"assets/agro-field-v1/scenario.json")
        self.pose = (-5., -3., 0.)
        truth = (*self.pose, 0, 0, 0, 1)
        self.free, self.blocked = (
            acquire(PERIOD_NS, truth, reference_raycast(physical_scene(self.base, case))).ranges_m
            for case in ("clear", "lane"))
        self.plan = ((-5.6, -3), (-1, -3))
        self.ctrl = ObstacleResponse(self.base, .1, Follower(self.plan), "wait")
        self.stamp = 0
        self.scan(self.blocked, 3)
        self.assertTrue(self.ctrl.braking)
        self.assertEqual(self.command(MotionCommand(.2, 0)), ZERO_MOTION)

    def scan(self, ranges, n=1):
        for _ in range(n):
            self.stamp += PERIOD_NS
            self.ctrl.observe(self.stamp, self.pose, ranges)

    def command(self, applied=ZERO_MOTION):
        return self.ctrl.target(self.stamp, self.pose, applied)

    def test_require_three_clear_scans_after_braking_and_reset_on_missing_ray(self):
        self.scan(self.free, 4)
        self.assertEqual(self.command(), ZERO_MOTION)
        self.scan(self.free, 2)
        for value in (None, 1.):
            partial = list(self.free)
            partial[193] = value
            self.scan(partial)
            self.scan(self.free, 2)
            self.assertEqual(self.command(), ZERO_MOTION)
        self.scan(self.free)
        self.assertGreater(self.command().forward_mps, 0.)
        self.assertEqual(self.ctrl.follower.waypoints, self.plan)
        self.assertEqual(self.ctrl.local_map.scenario, self.base)
        self.assertEqual([e["action"] for e in self.ctrl.events],
                         ["detected", "waiting", "cleared", "resumed"])
        self.scan(self.blocked, 3)
        self.assertTrue(self.ctrl.braking)
        self.assertEqual(len(self.ctrl.local_map.updates), 2)

    def test_timeout_never_resumes_when_hidden_or_still_occupied(self):
        self.assertEqual(self.command(), ZERO_MOTION)
        self.scan(self.blocked, 10)
        self.scan([None]*BEAMS, 90)
        self.assertEqual(self.command(), ZERO_MOTION)
        self.assertEqual(self.ctrl.status, "obstacle_stop")
        self.scan(self.free, 5)
        self.assertEqual(self.command(), ZERO_MOTION)
        self.assertEqual(len(self.ctrl.local_map.active), 1)

    def test_disk_behind_sensor_and_insufficient_coverage(self):
        disk = Obstacle("o", "circle", (-2., 0.), radius=.2)
        ranges = [4.]*BEAMS
        self.assertGreater(visible_free_beams(disk, (0, 0, 0), ranges, 4), 4)
        ranges[0] = 2.
        self.assertEqual(visible_free_beams(disk, (0, 0, 0), ranges, 4), 0)
        self.assertGreater(visible_free_beams(disk, (0, 0, math.pi), ranges, 4), 4)
        self.assertEqual(visible_free_beams(replace(disk, radius=.01), (0, 0, math.pi), ranges, 4), 0)
