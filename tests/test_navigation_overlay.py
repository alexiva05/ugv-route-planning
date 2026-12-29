"""Check Kit drawing batches against the actual scan coordinate convention."""
import io
import json
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, call

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, Scan
from ugv_route_planning.sensors.recording import PhysxRecorder
from ugv_route_planning.simulation.navigation_overlay import (
    HIT, PLAN, RAY, TRAIL, NavigationOverlay, scan_geometry,
)


def sample(x=0.0, q=(0, 0, 0, 1), hits=()):
    ranges = [None]*BEAMS
    for i, d in hits:
        ranges[i] = d
    return Scan(PERIOD_NS, (x, 0, 0, *q), tuple(ranges))


class OverlayTests(unittest.TestCase):
    def test_world_returns_and_stride(self):
        scan = sample(1, hits=[(90, 2), (181, 1), (270, 3)])
        origin, rays, hits = scan_geometry(scan, 5)
        self.assertEqual(origin, (1, 0, 0.15))
        self.assertEqual(rays, [hits[0], hits[2]])
        self.assertLess(math.dist(hits[0], (1, -2, 0.15)), 1e-10)
        self.assertLess(math.dist(hits[2], (1, 3, 0.15)), 1e-10)
        self.assertEqual(scan_geometry(scan, 1)[1], hits)

    def test_tilt_rotates_origin_and_ray(self):
        h = math.sqrt(0.5)
        origin, rays, _ = scan_geometry(sample(q=(0, h, 0, h), hits=[(180, 2)]), 1)
        self.assertLess(math.dist(origin, (0.15, 0, 0)), 1e-10)
        self.assertLess(math.dist(rays[0], (0.15, 0, -2)), 1e-10)

    def test_each_frame_replaces_old_returns_and_preserves_trail(self):
        draw = Mock()
        layer = NavigationOverlay(draw, [(0, 0), (1, 0), (1, 1)], (0, 0))
        layer.update(sample(0.1, hits=[(180, 1), (181, 2)]))
        self.assertEqual(draw.method_calls[:2], [call.clear_lines(), call.clear_points()])
        self.assertEqual([c.args[2][0] for c in draw.draw_lines.call_args_list], [RAY, PLAN, TRAIL])
        self.assertEqual(draw.draw_points.call_args.args[1], [HIT, HIT])
        draw.reset_mock()
        layer.update(sample(0.11))
        self.assertEqual(draw.method_calls[:2], [call.clear_lines(), call.clear_points()])
        draw.draw_points.assert_not_called()
        self.assertEqual(draw.draw_lines.call_args.args[1][-1], (0.11, 0, 0.055))
        self.assertEqual(len(layer.trail), 2)
        self.assertEqual(layer.frames, 2)

    def test_recorder_returns_exact_logged_sample_once(self):
        stream = io.StringIO()
        cast = Mock(return_value=1.0)
        rec = PhysxRecorder(stream, 1/60, cast)
        body = (0, 0, 0, 0, 0, 0, 1)
        for i in range(1, 6):
            self.assertIsNone(rec.step(i, body))
        scan = rec.step(6, body)
        NavigationOverlay(Mock(), [(0, 0), (1, 0)], (0, 0)).update(scan)
        self.assertEqual(cast.call_count, BEAMS)
        self.assertEqual(json.loads(stream.getvalue().splitlines()[1]), json.loads(json.dumps(vars(scan))))
        self.assertEqual(rec.finish()["scans"], 1)

    def test_invalid_stride(self):
        for step in (0, -1, 361):
            with self.assertRaises(ValueError):
                NavigationOverlay(Mock(), [(0, 0)], (0, 0), step)
