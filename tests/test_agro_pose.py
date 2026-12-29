"""Coordinate conventions independent of Isaac."""
import sys
import math
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.simulation.pose import pose, anchor


class PoseTests(unittest.TestCase):
    def test_identity_front_plus_y(self):
        self.assertAlmostEqual(pose((0,0,0,0,0,0,1))[3], math.pi/2)

    def test_spawn_heading_plus_x(self):
        state = (4,2,0,0,0,-math.sqrt(.5),math.sqrt(.5))
        self.assertAlmostEqual(pose(state)[3], 0.)

    def test_joint_anchor_rotation(self):
        state = (4,2,0,0,0,-math.sqrt(.5),math.sqrt(.5))
        x,y,z = anchor(state,(0.,1.,0.))
        self.assertAlmostEqual(x,5.)
        self.assertAlmostEqual(y,2.)
        self.assertAlmostEqual(z,0.)


if __name__ == "__main__":
    unittest.main()
