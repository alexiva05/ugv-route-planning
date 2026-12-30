import csv
import io
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.drive import DifferentialDrive, MemoryTrackBackend, MotionCommand, ZERO_MOTION
from ugv_route_planning.experiments.classical import control_pose
from ugv_route_planning.experiments.gyro_comparison import OdometryLog
from ugv_route_planning.localization.dead_reckoning import Pose2D
from ugv_route_planning.localization.odometry import CalibratedOdometry, DT, HZ


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.start = Pose2D(1., 2., 0.)
        self.truth = (2., 2., -0.5, 0.3, 0., 0.)
        self.odom = CalibratedOdometry(self.start)
        self.bias = math.radians(0.1)

    def test_control_at_calibration_boundary_and_first_interval(self):
        for _ in range(HZ):
            with self.assertRaises(ValueError):
                control_pose("odometry", self.truth, self.odom)
            self.assertIsNone(self.odom.step(ZERO_MOTION, self.bias))
        self.assertEqual(control_pose("odometry", self.truth, self.odom), (1., 2., 0.))
        applied = MotionCommand(0.1, -0.2)
        estimate = self.odom.step(applied, self.bias + 0.3)
        self.assertEqual(estimate.pose, self.start.advance(DT, applied, 0.3))
        self.assertAlmostEqual(self.odom.pose.yaw, 0.3*DT)

    def test_no_truth_fallback_and_no_truth_waypoint_switch(self):
        for source in ("odometry", "unknown"):
            with self.assertRaises(ValueError):
                control_pose(source, self.truth, None)
        for _ in range(HZ):
            self.odom.step(ZERO_MOTION, self.bias)
        follower = Follower(((1., 2.), (2., 2.)))
        self.assertEqual(control_pose("physx", self.truth, None), (2., 2., 0.3))
        for source in ("odometry", "physx"):
            pose = control_pose(source, self.truth, self.odom)
            command = follower.target(*pose, ZERO_MOTION)
            self.assertEqual(command.stopped, source == "physx")
            self.assertEqual(follower.done, source == "physx")

    def test_reject_bad_calibration(self):
        for _ in range(HZ-1):
            self.odom.step(ZERO_MOTION, self.bias)
        with self.assertRaises(ValueError):
            self.odom.step(ZERO_MOTION, self.bias + 0.1)
        self.assertIsNone(self.odom.pose)
        with self.assertRaises(ValueError):
            self.odom.step(MotionCommand(0.1, 0), 0)

    def test_closed_loop_uses_applied_commands_with_displaced_reference(self):
        drive = DifferentialDrive(MemoryTrackBackend())
        follower = Follower(((1., 2.), (1.3, 2.)))
        for _ in range(HZ):
            self.odom.step(drive.current, self.bias)
        for _ in range(600):
            feedback = control_pose("odometry", self.truth, self.odom)
            drive.step(follower.target(*feedback, drive.current), DT)
            self.odom.step(drive.current, self.bias)
            if follower.done:
                break
        self.assertTrue(follower.done)
        self.assertTrue(drive.current.stopped)
        self.assertLessEqual(abs(self.odom.pose.x-1.3), 0.06)
        self.assertGreater(abs(self.truth[0]-1.3), 0.25)

    def test_log_includes_start_but_scores_only_motion_intervals(self):
        stream = io.StringIO()
        log = OdometryLog(stream)
        log.record(10**9, self.truth, self.start, 1)
        log.record(round(61*DT*1e9), self.truth, Pose2D(2.5, 2., 0.), 1)
        self.assertEqual(log.summary(0.)["samples"], 1)
        self.assertEqual(log.summary(0.)["rmse_xy_m"], 0.5)
        rows = list(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual(len(rows), 2)
        self.assertEqual(float(rows[0]["physx_yaw_rad"]), 0.3)
        self.assertEqual(float(rows[1]["odom_x_m"]), 2.5)
