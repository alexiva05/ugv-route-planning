import sys
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.control.obstacle_response import ObstacleResponse
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.drive import ZERO_MOTION
from ugv_route_planning.experiments.kit_replay import navigation_at
from ugv_route_planning.planning.scenario import Obstacle, Scenario
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, acquire
from ugv_route_planning.sensors.reference import reference_raycast


class TrackingTests(unittest.TestCase):
    base = Scenario.load(ROOT/"assets/agro-field-v1/scenario.json")
    pose = (-5., -3., 0.)
    plan = ((-5.6, -3), (-1, -3))

    def setUp(self):
        self.ctrl = ObstacleResponse(self.base, .1, Follower(self.plan), "track")
        self.stamp = 0

    def scan(self, ranges, n=1):
        for _ in range(n):
            self.stamp += PERIOD_NS
            self.ctrl.observe(self.stamp, self.pose, ranges)

    def beams(self, *ys):
        objects = tuple(Obstacle(str(i), "circle", (-2.3, y), radius=.16) for i, y in enumerate(ys))
        scene = replace(self.base, obstacles=(*self.base.obstacles, *objects))
        return acquire(PERIOD_NS, (*self.pose, 0, 0, 0, 1), reference_raycast(scene)).ranges_m

    def command(self):
        return self.ctrl.target(self.stamp, self.pose, ZERO_MOTION)

    def test_crossing_keeps_one_disk_even_after_brief_dropout(self):
        self.scan(self.beams(-2.5), 3)
        first = self.stamp
        self.assertEqual(self.command(), ZERO_MOTION)
        for i in range(1, 21):
            self.scan([None]*BEAMS if i == 8 else self.beams(-2.5-.05*i))
            self.assertEqual(self.command(), ZERO_MOTION)
        local = self.ctrl.local_map
        self.assertEqual(len(local.updates), 1)
        self.assertEqual(len(local.scenario.obstacles), len(self.base.obstacles)+1)
        self.assertEqual(set(local.active), {"Observed_1"})
        for stamp, y in ((self.stamp, -3.5), (first, -2.5)):
            _, disks, _ = navigation_at(self.plan, self.ctrl.events, stamp)
            self.assertEqual(len(disks), 1)
            self.assertAlmostEqual(disks[0][0][1], y, delta=.06)
        self.scan([None]*BEAMS, 80)
        self.assertEqual(self.command(), ZERO_MOTION)
        self.assertEqual(self.ctrl.status, "obstacle_stop")

    def test_previous_position_must_also_be_visible_before_restart(self):
        self.scan(self.beams(-2.5), 3)
        self.assertEqual(self.command(), ZERO_MOTION)
        for i in range(1, 21):
            self.scan(self.beams(-2.5-.05*i))
        free = [8.]*BEAMS
        self.scan(free, 2)
        partial = free.copy()
        partial[190] = None
        self.scan(partial)
        self.scan(free, 2)
        self.assertEqual(self.command(), ZERO_MOTION)
        self.scan(free)
        self.assertGreater(self.command().forward_mps, 0.)
        self.assertEqual(self.ctrl.local_map.scenario, self.base)
        self.assertFalse(self.ctrl.local_map.history)
        self.assertEqual(navigation_at(self.plan, self.ctrl.events, self.stamp)[1], [])

    def test_unconfirmed_second_object_resets_clearance(self):
        self.scan(self.beams(-2.5), 3)
        self.assertEqual(self.command(), ZERO_MOTION)
        free = [8.]*BEAMS
        self.scan(free, 2)
        self.scan([8. if i > 180 else d for i, d in enumerate(self.beams(-3.5))])
        self.assertTrue(self.ctrl.local_map.pending)
        self.scan(free, 2)
        self.assertEqual(self.command(), ZERO_MOTION)
        self.scan(free)
        self.assertGreater(self.command().forward_mps, 0.)

    def test_two_objects_and_partial_clearance(self):
        self.scan(self.beams(-2.5, -3.5), 4)
        self.assertEqual(len(self.ctrl.local_map.active), 2)
        self.assertEqual(self.command(), ZERO_MOTION)
        ranges = [8. if i > 180 else d for i, d in enumerate(self.beams(-3.45))]
        self.scan(ranges, 3)
        self.assertEqual(len(self.ctrl.local_map.active), 1)
        self.assertEqual(self.command(), ZERO_MOTION)

    def test_off_matches_original_follower_and_ignores_scans(self):
        direct = Follower(self.plan)
        self.ctrl = ObstacleResponse(self.base, .1, Follower(self.plan), "off")
        self.scan(self.beams(-2.5), 3)
        self.assertEqual(self.command(), direct.target(*self.pose, ZERO_MOTION))
        self.assertFalse(self.ctrl.events)
