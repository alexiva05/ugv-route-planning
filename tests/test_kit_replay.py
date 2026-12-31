import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.kit_replay import Recording, body_quaternion, navigation_at
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, Scan, ros_base_pose
from ugv_route_planning.simulation.navigation_overlay import NavigationOverlay


class KitReplayTests(unittest.TestCase):
    def test_restore_body_with_roll_pitch_and_yaw(self):
        q = tuple(v/math.sqrt(30) for v in (1, -2, 3, 4))
        restored = body_quaternion(ros_base_pose((1, 2, 3, *q))[3:])
        self.assertLess(math.dist(restored, q), 1e-12)

    def test_navigation_is_reversible(self):
        plan = [[0, 0], [1, 0]]
        new = [[0, 0], [0, 1]]
        obj = dict(center_m=[1, 0], radius_m=.3)
        events = [dict(stamp_ns=100, action="detected", **obj),
                  dict(stamp_ns=200, action="replanned", waypoints_xy_m=new),
                  dict(stamp_ns=300, action="cleared", **obj)]
        self.assertEqual(navigation_at(plan, events, 300), (new, [], "cleared"))
        self.assertEqual(navigation_at(plan, events, 100), (plan, [([1, 0], .3)], "detected"))
        self.assertEqual(navigation_at(plan, events, 99), (plan, [], None))

    def test_disappearance_and_crossing_use_step_at_end_of_scan(self):
        rec = object.__new__(Recording)
        rec.fixture = {"center": [1., 1.]}
        rec.scans = [None]*4
        rec.events = []
        rec.plan = [[0, 0], [1, 0]]
        rec.stride = 6
        rec.motion = None
        rec.removal = 12
        self.assertEqual(rec.center(1), [1., 1.])
        self.assertIsNone(rec.center(2))
        self.assertEqual(rec.event_frames(), [2])
        rec.removal = None
        rec.motion = [(1., 12-i) for i in range(1, 25)]
        self.assertEqual(rec.event_frames(), [1])
        self.assertEqual(rec.center(1), (1., 0.))

    def test_hide_laser_without_losing_trail_or_plan(self):
        draw = Mock()
        layer = NavigationOverlay(draw, [(0, 0), (1, 0)], (0, 0))
        scan = Scan(PERIOD_NS, (.5, 0, 0, 0, 0, 0, 1), (1.,)*BEAMS)
        layer.update(scan, show_laser=False)
        self.assertEqual(draw.draw_lines.call_count, 2)
        draw.draw_points.assert_not_called()
