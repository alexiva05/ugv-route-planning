import csv
import json
import math
import sys
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.crossing import Crossing, positions, radial_errors
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, Scan


class CrossingTests(unittest.TestCase):
    def test_motion_and_holds(self):
        fixed, moving = Crossing("fixed"), Crossing("crossing")
        for t in (0, 5, 9, 13, 30):
            self.assertEqual(fixed.position(t), (-2.2, -2.36, .35))
        for t, y in ((0, -2.36), (5, -2.36), (9, -3), (13, -3.64), (30, -3.64)):
            self.assertAlmostEqual(moving.position(t)[1], y)
        with self.assertRaises(ValueError):
            Crossing("other").position(0)

    def test_truth_log_requires_measured_motion_and_complete_steps(self):
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            motion = Crossing("crossing")
            (folder/"metadata.json").write_text(json.dumps(dict(lane_motion=asdict(motion))))
            for mode in ("crossing", "fixed"):
                with (folder/"cylinder.csv").open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(["step", "x_m", "y_m", "z_m"])
                    for i in range(1, 841):
                        writer.writerow([i, *Crossing(mode).position(i/60)])
                if mode == "crossing":
                    self.assertAlmostEqual(positions(folder, "crossing", 840)[539][1], -3.)
                    with self.assertRaises(ValueError):
                        positions(folder, "crossing", 839)
                else:
                    with self.assertRaises(ValueError):
                        positions(folder, "crossing", 840)

    def test_sidewall_check_rotates_beam_and_ignores_background(self):
        ranges, names = [1.]*BEAMS, ["/World/AgroField/Bed_2"]*BEAMS
        ranges[180], names[180] = 1.84, "/World/AgroField/TestBarrel"
        q = math.sqrt(.5)
        scan = Scan(PERIOD_NS, (1., 1., 0., 0., 0., q, q), tuple(ranges))
        errors = list(radial_errors(scan, names, (1., 3.), .16))
        self.assertEqual(len(errors), 1)
        self.assertAlmostEqual(errors[0], 0.)
        self.assertAlmostEqual(next(radial_errors(scan, names, (1., 3.1), .16)), .1)
