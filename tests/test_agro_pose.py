"""Coordinate conventions independent of Isaac."""
import importlib.util
import math
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location("run_agro_field", Path(__file__).resolve().parents[1]/"scripts/run_agro_field.py")
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


class PoseTests(unittest.TestCase):
    def test_identity_front_plus_y(self):
        self.assertAlmostEqual(runner.pose((0,0,0,0,0,0,1))[3], math.pi/2)

    def test_spawn_heading_plus_x(self):
        state = (4,2,0,0,0,-math.sqrt(.5),math.sqrt(.5))
        self.assertAlmostEqual(runner.pose(state)[3], 0.)

    def test_joint_anchor_rotation(self):
        state = (4,2,0,0,0,-math.sqrt(.5),math.sqrt(.5))
        x,y,z = runner.anchor(state,(0.,1.,0.))
        self.assertAlmostEqual(x,5.)
        self.assertAlmostEqual(y,2.)
        self.assertAlmostEqual(z,0.)


if __name__ == "__main__":
    unittest.main()
