import io
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.recording import read_scans
from ugv_route_planning.sensors.reference import reference_raycast, synthesize


class ReferenceTests(unittest.TestCase):
    scenario = Scenario.load(ROOT/"assets/agro-field-v0/scenario.json")

    def test_trunk_and_no_invisible_border(self):
        cast = reference_raycast(self.scenario)
        self.assertAlmostEqual(cast((0,4.9,0), (1,0,0), 40), 4.75)
        self.assertIsNone(cast((0,4.9,0), (1,0,0), 4))
        self.assertIsNone(cast((0,4.9,0), (0,1,0), 40))
        self.assertIsNone(cast((6,4.9,0), (1,0,0), 40))

    def test_beds_and_turn(self):
        src = io.StringIO("sim_s,x_m,y_m,heading_rad\n0,-4,-2.6,0\n0.1,-4,-2.6,0\n"
                          f"0.2,-4,-2.6,{math.pi/2}\n0.21666667,-4,-2.6,1.58\n")
        dest = io.StringIO()
        synthesize(self.scenario, src, dest)
        dest.seek(0)
        a, b = read_scans(dest)
        self.assertIsNone(a.ranges_m[180])
        self.assertAlmostEqual(a.ranges_m[90], 1)
        self.assertAlmostEqual(a.ranges_m[270], 1)
        self.assertAlmostEqual(b.ranges_m[180], 1)

    def test_missing_frame(self):
        with self.assertRaises(ValueError):
            synthesize(self.scenario, io.StringIO("sim_s,x_m,y_m,heading_rad\n0,0,0,0\n0.2,0,0,0\n"),
                       io.StringIO())
