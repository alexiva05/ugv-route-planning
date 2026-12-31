import importlib.util
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.sensor_replay import synchronize
from ugv_route_planning.localization.dead_reckoning import Pose2D
from ugv_route_planning.ros2.bridge import populate_imu, populate_odom


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.rows = [dict(stamp_ns=round(i/60*1e9), wx_rad_s=0.01, wy_rad_s=-0.03,
                          wz_rad_s=0.02 if i <= 60 else 0.12, forward_command_mps=float(i > 60),
                          yaw_command_rad_s=0, gyro_x_m=999) for i in range(1, 72)]
        self.scans = [Obj(stamp_ns=i*100_000_000) for i in range(1, 12)]

    def frames(self):
        return list(synchronize(self.rows, self.scans, Pose2D(0., 0., 0.), 71))

    def test_grid_and_partial_last_cycle(self):
        frames = self.frames()
        self.assertEqual(len(frames), 71)
        self.assertEqual([f.stamp_ns for f in frames if f.scan], [s.stamp_ns for s in self.scans])
        self.assertTrue(all(f.scan is None for f in frames[-5:]))
        self.assertEqual(frames[-1].stamp_ns, 1_183_333_333)
        self.assertTrue(all(f.odom is None for f in frames[:60]))
        self.assertTrue(all(f.odom for f in frames[60:]))

    def test_raw_rates_and_corrected_odom(self):
        f = self.frames()[-1]
        self.assertEqual(f.rates, (0.01, -0.03, 0.12))
        self.assertAlmostEqual(f.odom.yaw_rate, 0.1)
        self.assertAlmostEqual(f.odom.pose.yaw, 0.1 * 11 / 60)
        self.assertAlmostEqual(f.odom.pose.x, 4.7 * math.sin(f.odom.pose.yaw))
        self.assertEqual(f.odom.forward, 0.47)

    def test_reject_wrong_clocks_and_missing_or_extra_samples(self):
        for rows, scans in ((self.rows[:-1], self.scans), (self.rows, self.scans[:-1]),
                            (self.rows, self.scans + [self.scans[-1]]),
                            (self.rows + [self.rows[-1]], self.scans)):
            with self.assertRaises(ValueError):
                list(synchronize(rows, scans, Pose2D(0., 0., 0.), 71))
        self.scans[-1].stamp_ns += 1
        with self.assertRaises(ValueError):
            self.frames()

    def test_invalid_gyro_and_motion_during_settle(self):
        for key, value in (("stamp_ns", 1), ("wx_rad_s", math.nan), ("wy_rad_s", math.inf),
                           ("wz_rad_s", math.nan), ("forward_command_mps", 1.0)):
            with self.subTest(key=key):
                original = self.rows[5][key]
                self.rows[5][key] = value
                with self.assertRaises(ValueError):
                    self.frames()
                self.rows[5][key] = original

    def test_ros_fields_without_runtime(self):
        f = self.frames()[-1]
        imu = Obj(header=Obj(), angular_velocity=Obj(), orientation_covariance=[0.]*9,
                  linear_acceleration_covariance=[0.]*9)
        odom = Obj(header=Obj(), pose=Obj(pose=Obj(position=Obj(), orientation=Obj())),
                   twist=Obj(twist=Obj(linear=Obj(), angular=Obj())))
        stamp = Obj(sec=1, nanosec=183333333)
        populate_imu(imu, stamp, f.rates)
        populate_odom(odom, stamp, f.odom)
        self.assertEqual(imu.header.stamp, odom.header.stamp)
        self.assertEqual((imu.header.frame_id, odom.header.frame_id, odom.child_frame_id),
                         ("sim_base_link", "sim_world", "sim_base_link"))
        self.assertEqual(imu.angular_velocity.z, 0.12)
        self.assertEqual(imu.linear_acceleration_covariance[0], -1.)
        self.assertEqual(imu.orientation_covariance[0], -1.)
        self.assertAlmostEqual(odom.pose.pose.orientation.z, math.sin(f.odom.pose.yaw/2))
        self.assertAlmostEqual(odom.twist.twist.angular.z, 0.1)
        self.assertEqual(odom.twist.twist.linear.x, 0.47)

    @unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires ROS 2")
    def test_ros_roundtrip(self):
        from builtin_interfaces.msg import Time
        from nav_msgs.msg import Odometry
        from rclpy.serialization import deserialize_message, serialize_message
        from sensor_msgs.msg import Imu

        f = self.frames()[-1]
        stamp = Time(sec=1, nanosec=183333333)
        imu, odom = Imu(), Odometry()
        populate_imu(imu, stamp, f.rates)
        populate_odom(odom, stamp, f.odom)
        for msg in (imu, odom):
            self.assertEqual(deserialize_message(serialize_message(msg), type(msg)), msg)
