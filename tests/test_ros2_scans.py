import importlib.util
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.ros2.bridge import populate
from ugv_route_planning.sensors.lidar import Scan


def transform():
    return Obj(header=Obj(), transform=Obj(translation=Obj(), rotation=Obj()))


class RosTests(unittest.TestCase):
    scan = Scan(1_200_000_000, (2,3,4,0,0,0,1), (None, 0.8) + (2.0,)*358)

    def test_synchronized_scan_pose_tf_clock(self):
        laser = Obj(header=Obj())
        pose = Obj(header=Obj(), pose=Obj(position=Obj(), orientation=Obj()))
        dynamic, static, clock = transform(), transform(), Obj(clock=Obj())
        populate(self.scan, laser, pose, dynamic, static, clock)
        self.assertEqual((clock.clock.sec, clock.clock.nanosec), (1, 200_000_000))
        for msg in (laser, pose, dynamic, static):
            self.assertEqual(msg.header.stamp, clock.clock)
        self.assertEqual(laser.header.frame_id, static.child_frame_id)
        self.assertEqual(static.header.frame_id, dynamic.child_frame_id)
        self.assertEqual(dynamic.header.frame_id, pose.header.frame_id)
        self.assertEqual(dynamic.transform.translation, pose.pose.position)
        self.assertEqual(dynamic.transform.rotation, pose.pose.orientation)
        self.assertEqual(static.transform.translation.z, 0.15)
        self.assertEqual(static.transform.rotation.w, 1.0)
        self.assertAlmostEqual(laser.angle_min + laser.angle_increment*359, laser.angle_max)
        self.assertEqual(laser.scan_time, 0.1)
        self.assertEqual(laser.time_increment, 0)
        self.assertEqual(laser.ranges[0], math.inf)
        self.assertAlmostEqual(laser.ranges[1], 0.8)

    @unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires ROS 2")
    def test_ros_serialization(self):
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from rclpy.serialization import serialize_message, deserialize_message
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan

        messages = LaserScan(), PoseStamped(), TransformStamped(), TransformStamped(), Clock()
        populate(self.scan, *messages)
        for msg in messages:
            self.assertEqual(deserialize_message(serialize_message(msg), type(msg)), msg)
