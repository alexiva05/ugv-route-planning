import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.sensors.lidar import (
    PERIOD_NS, acquire, ros_base_pose, sample_stride,
)
from ugv_route_planning.sensors.physx import scene_raycast
from ugv_route_planning.simulation.pose import rotate


class LidarTests(unittest.TestCase):
    def test_schedule(self):
        self.assertEqual(sample_stride(1/60), 6)
        self.assertEqual(sample_stride(1/120), 12)
        for dt in (0, 1/55, 1/5, math.nan):
            with self.assertRaises(ValueError):
                sample_stride(dt)

    def test_forward_left_up(self):
        for q in [(0, 0, 0, 1), (0, 0, -0.5**0.5, 0.5**0.5), (0.5, -0.5, 0.5, 0.5)]:
            converted = ros_base_pose((1, 2, 3, *q))
            for base, usd in [((1,0,0), (0,1,0)), ((0,1,0), (-1,0,0)), ((0,0,1), (0,0,1))]:
                self.assertLess(math.dist(rotate(converted[3:], base), rotate(q, usd)), 1e-12)

    def test_scan_layout_and_clipping(self):
        rays = []
        def cast(origin, direction, limit):
            self.assertEqual(origin, (1, 2, 0.15))
            self.assertEqual(limit, 40)
            rays.append(direction)
            return {1: 0.01, 2: 40.0, 3: 40.1, 4: 0.1}.get(len(rays))

        scan = acquire(PERIOD_NS, (1,2,0,0,0,0,1), cast)
        self.assertEqual(scan.ranges_m[:5], (None, 40, None, 0.1, None))
        self.assertEqual(len(rays), 360)
        for i, expected in enumerate([(-1,0,0),(0,-1,0),(1,0,0),(0,1,0)]):
            self.assertLess(math.dist(rays[i*90], expected), 1e-12)

    def test_unordered_hits_and_self_filter(self):
        hits = [("/World/UGV/Colliders/Track", 0.12), ("/World/Bed", 5),
                ("/World/UGV", 0), ("/World/UGV2", 2), ("/World/Tree", 4)]
        def query(origin, direction, limit, visit):
            for path, distance in hits:
                self.assertTrue(visit(SimpleNamespace(collision=path, distance=distance)))
        cast = scene_raycast("/World/UGV", SimpleNamespace(raycast_all=query), lambda *x: x)
        self.assertEqual(cast((0,0,0), (1,0,0), 40), 2)
        hits.clear()
        self.assertIsNone(cast((0,0,0), (1,0,0), 40))

    def test_reject_invalid_measurement(self):
        with self.assertRaises(ValueError):
            acquire(PERIOD_NS, (0,0,0,0,0,0,1), lambda *args: math.nan)
        with self.assertRaises(ValueError):
            ros_base_pose((0,)*7)
