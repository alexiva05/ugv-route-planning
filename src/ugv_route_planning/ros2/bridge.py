"""Publish simulated observations only. Never subscribe to or send drive commands."""
import math
import time
from array import array

from ..sensors.lidar import (ANGLE_MIN, ANGLE_STEP, BASE_FRAME, BEAMS, MOUNT, RANGE_MAX,
                             RANGE_MIN, RATE_HZ, SCAN_FRAME, WORLD_FRAME)


def populate(scan, laser, pose, dynamic, static, clock):
    """Populate ROS messages with one consistent acquisition timestamp."""
    stamp = clock.clock
    stamp.sec, stamp.nanosec = divmod(scan.stamp_ns, 1_000_000_000)
    laser.header.stamp = pose.header.stamp = dynamic.header.stamp = static.header.stamp = stamp
    laser.header.frame_id = static.child_frame_id = SCAN_FRAME
    static.header.frame_id = dynamic.child_frame_id = BASE_FRAME
    pose.header.frame_id = dynamic.header.frame_id = WORLD_FRAME

    laser.angle_min = ANGLE_MIN
    laser.angle_max = ANGLE_MIN + (BEAMS-1)*ANGLE_STEP
    laser.angle_increment = ANGLE_STEP
    laser.scan_time = 1.0/RATE_HZ
    laser.time_increment = 0.0
    laser.range_min, laser.range_max = RANGE_MIN, RANGE_MAX
    laser.ranges = array("f", (math.inf if v is None else v for v in scan.ranges_m))

    for v in (pose.pose.position, dynamic.transform.translation):
        v.x, v.y, v.z = map(float, scan.truth[:3])
    for q in (pose.pose.orientation, dynamic.transform.rotation):
        q.x, q.y, q.z, q.w = map(float, scan.truth[3:])
    t = static.transform.translation
    t.x, t.y, t.z = MOUNT
    static.transform.rotation.w = 1.0


def publish(scans, follow=False, clock_enabled=False):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    rclpy.init(args=[])
    node = rclpy.create_node("ugv_sim_observations")
    try:
        laser_pub = node.create_publisher(LaserScan, "/ugv_sim/scan", qos_profile_sensor_data)
        truth_pub = node.create_publisher(PoseStamped, "/ugv_sim/ground_truth", 10)
        clock_pub = node.create_publisher(Clock, "/clock", 1) if clock_enabled else None
        tf = TransformBroadcaster(node)
        tf_static = StaticTransformBroadcaster(node)
        start = None
        for scan in scans:
            if not rclpy.ok():
                break
            laser, pose, clock = LaserScan(), PoseStamped(), Clock()
            dynamic, static = TransformStamped(), TransformStamped()
            populate(scan, laser, pose, dynamic, static, clock)
            if start is None:
                tf_static.sendTransform(static)
                start = time.monotonic() - scan.stamp_ns/1e9
            if not follow:
                time.sleep(max(0.0, start + scan.stamp_ns/1e9 - time.monotonic()))
            if clock_pub is not None:
                clock_pub.publish(clock)
            tf.sendTransform(dynamic)
            truth_pub.publish(pose)
            laser_pub.publish(laser)
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
