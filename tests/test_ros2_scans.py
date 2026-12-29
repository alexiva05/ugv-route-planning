import importlib.util
import math
import struct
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

    def assert_laser_wire_values(self, source, received):
        # LaserScan scalars are float32 on the wire, Python float is binary64.
        # Compare exactly after one independent round to the declared wire type.
        for key in ("angle_min", "angle_max", "angle_increment", "time_increment",
                    "scan_time", "range_min", "range_max"):
            expected = struct.unpack("<f", struct.pack("<f", getattr(source, key)))[0]
            self.assertEqual(getattr(received, key), expected, key)
        for key in ("header", "ranges", "intensities"):
            self.assertEqual(getattr(received, key), getattr(source, key), key)

    def test_float32_rounding_still_rejects_changed_angle(self):
        from array import array
        source = Obj(header=Obj(), intensities=[])
        pose = Obj(header=Obj(), pose=Obj(position=Obj(), orientation=Obj()))
        populate(self.scan, source, pose, transform(), transform(), Obj(clock=Obj()))
        wire = Obj(**{k: array("f", [v])[0] if isinstance(v, float) else v
                      for k,v in vars(source).items()})
        self.assertNotEqual(source.angle_min, wire.angle_min)
        self.assert_laser_wire_values(source, wire)
        wire.angle_min += 2**-22  # one float32 step near -pi
        with self.assertRaisesRegex(AssertionError, "angle_min"):
            self.assert_laser_wire_values(source, wire)

    @unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires ROS 2")
    def test_ros_serialization(self):
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from rclpy.serialization import serialize_message, deserialize_message
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan

        messages = LaserScan(), PoseStamped(), TransformStamped(), TransformStamped(), Clock()
        populate(self.scan, *messages)
        for msg in messages:
            with self.subTest(message=type(msg).__name__):
                received = deserialize_message(serialize_message(msg), type(msg))
                if isinstance(msg, LaserScan):
                    self.assert_laser_wire_values(msg, received)
                else:
                    self.assertEqual(received, msg)
