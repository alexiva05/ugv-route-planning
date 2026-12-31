import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"scripts"))
from audit_waypoints import measure


def sample(x, ref=None):
    odom = Obj(pose=Obj(x=x, y=0.)) if x is not None else None
    scan = Obj(truth=(ref, 0.)) if ref is not None else None
    return Obj(odom=odom, scan=scan)


class WaypointTests(unittest.TestCase):
    def test_intermediate_estimate_and_partial_final_cycle(self):
        frames = [sample(None, 0.), sample(0.06), sample(0.2, 0.1), sample(0.5)]
        stats = measure(frames, (0.3, 0.), [(0., 0.)], 0.06)
        self.assertEqual((stats["matched_samples"], stats["odometry_samples"]), (2, 3))
        self.assertAlmostEqual(stats["rmse_xy_m"], math.sqrt(0.025))
        self.assertAlmostEqual(stats["max_error_m"], 0.2)
        self.assertTrue(stats["targets"][0]["odom_entered_radius"])
        self.assertEqual(stats["targets"][0]["min_physx_m"], 0.1)

    def test_same_last_timestamp_counted_once(self):
        frames = [sample(0.5, 0.5), sample(0.10, 0.05)]
        stats = measure(frames, (0.05, 0.), [(0., 0.)], 0.06)
        self.assertEqual(stats["matched_samples"], 2)
        self.assertFalse(stats["targets"][0]["odom_entered_radius"])
        with self.assertRaises(ValueError):
            measure(frames, (0.2, 0.), [(0., 0.)], 0.06)

    def test_no_estimate(self):
        with self.assertRaises(ValueError):
            measure([sample(None, 0.)], (0., 0.), [(0., 0.)], 0.06)
