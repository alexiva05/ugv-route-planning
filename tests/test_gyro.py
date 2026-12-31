import io
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.drive import MotionCommand
from ugv_route_planning.experiments.gyro_comparison import Comparison
from ugv_route_planning.localization.dead_reckoning import Pose2D
from ugv_route_planning.sensors.gyro import body_rates


def yaw(angle):
    return (0, 0, math.sin(angle/2), math.cos(angle/2))


class GyroTests(unittest.TestCase):
    def test_stationary_and_quaternion_sign(self):
        q = yaw(0.7)
        self.assertEqual(body_rates(q, tuple(-x for x in q), 0.1), (0, 0, 0))

    def test_cross_pi(self):
        omega = body_rates(yaw(math.radians(179)), yaw(math.radians(-179)), 0.1)
        self.assertAlmostEqual(omega[2], math.radians(20))

    def test_body_axis_after_yaw(self):
        h = math.sqrt(0.5)
        wx, wy, wz = body_rates((0,0,h,h), (0.5,0.5,0.5,0.5), 1)
        self.assertAlmostEqual(wx, math.pi/2)
        self.assertAlmostEqual(wy, 0)
        self.assertAlmostEqual(wz, 0)

    def test_zero_gyro_overrides_turn_command(self):
        self.assertEqual(Pose2D(0,0,0).advance(1, MotionCommand(1,1), 0), Pose2D(0.47,0,0))

    def test_constant_curvature(self):
        p = Pose2D(0,0,0).advance(math.pi/2, MotionCommand(1,0), 1)
        self.assertAlmostEqual(p.x, 0.47)
        self.assertAlmostEqual(p.y, 0.47)
        self.assertAlmostEqual(p.yaw, math.pi/2)

    def observer(self, bias=0):
        scenario = SimpleNamespace(start=(0,0), yaw=0)
        return Comparison(io.StringIO(), scenario, yaw(0), 1/60, bias)

    def test_translation_reference_only_affects_score(self):
        a,b = self.observer(), self.observer()
        for i in range(1,61):
            for obs,x in ((a,0),(b,30)):
                obs.step(round(i/60*1e9), MotionCommand(0.1,0), (x,0,0,*yaw(0)))
        self.assertEqual(a.poses,b.poses)
        self.assertNotEqual(a.summary(), b.summary())

    def test_bias_and_missing_sample(self):
        obs = self.observer(0.1)
        for i in range(1,61):
            obs.step(round(i/60*1e9), MotionCommand(), (0,0,0,*yaw(0)))
        self.assertAlmostEqual(obs.poses["gyro"].yaw, math.radians(0.1))
        self.assertEqual(obs.poses["commands"].yaw, 0)
        with self.assertRaises(ValueError):
            obs.step(1_100_000_000, MotionCommand(), (0,0,0,*yaw(0)))

    def test_reject_bad_inputs(self):
        for dt in (0,-1,float("nan")):
            with self.assertRaises(ValueError):
                body_rates(yaw(0), yaw(0), dt)
        with self.assertRaises(ValueError):
            body_rates(yaw(0), (0,0,0,0), 0.1)
