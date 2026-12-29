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


def populate_imu(imu, stamp, rates):
    imu.header.frame_id = BASE_FRAME
    imu.header.stamp = stamp
    imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = rates
    # Raw gyroscope only. Do not invent acceleration or absolute orientation.
    imu.orientation_covariance[0] = -1.0
    imu.linear_acceleration_covariance[0] = -1.0


def populate_odom(msg, stamp, estimate):
    msg.header.frame_id = WORLD_FRAME
    msg.header.stamp = stamp
    msg.child_frame_id = BASE_FRAME
    pose = msg.pose.pose
    pose.position.x, pose.position.y = estimate.pose.x, estimate.pose.y
    pose.orientation.z = math.sin(estimate.pose.yaw/2)
    pose.orientation.w = math.cos(estimate.pose.yaw/2)
    msg.twist.twist.linear.x = estimate.forward
    msg.twist.twist.angular.z = estimate.yaw_rate


def publish(scans, follow=False, clock_enabled=False):
    from ..experiments.sensor_replay import Frame
    frames = (Frame(scan.stamp_ns, scan) for scan in scans)
    publish_frames(frames, follow=follow, clock_enabled=clock_enabled)


def publish_frames(frames, *, follow=False, clock_enabled=False, sensors=False, wait=False):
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
        clock_pub = node.create_publisher(Clock, "/clock", 10 if sensors else 1) if clock_enabled else None
        pubs = [laser_pub, truth_pub]
        if clock_pub is not None:
            pubs.append(clock_pub)
        if sensors:
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import Imu
            imu_pub = node.create_publisher(Imu, "/ugv_sim/imu", qos_profile_sensor_data)
            odom_pub = node.create_publisher(Odometry, "/ugv_sim/odom", 10)
            pubs.extend((imu_pub, odom_pub))
        tf = TransformBroadcaster(node)
        tf_static = StaticTransformBroadcaster(node)
        if wait:
            deadline = time.monotonic() + 8
            while not all(pub.get_subscription_count() for pub in pubs):
                if time.monotonic() > deadline:
                    raise TimeoutError("Missing ROS subscribers")
                rclpy.spin_once(node, timeout_sec=0.02)

        start = None
        sent_static = False
        for frame in frames:
            if not rclpy.ok():
                break
            clock = Clock()
            stamp = clock.clock
            stamp.sec, stamp.nanosec = divmod(frame.stamp_ns, 1_000_000_000)
            if frame.scan is not None:
                laser, pose = LaserScan(), PoseStamped()
                dynamic, static = TransformStamped(), TransformStamped()
                populate(frame.scan, laser, pose, dynamic, static, clock)
                if not sent_static:
                    tf_static.sendTransform(static)
                    sent_static = True
            if start is None:
                start = time.monotonic() - frame.stamp_ns/1e9
            if not follow:
                time.sleep(max(0.0, start + frame.stamp_ns/1e9 - time.monotonic()))
            if not rclpy.ok():
                break
            if clock_pub is not None:
                clock_pub.publish(clock)
            if sensors:
                imu = Imu()
                populate_imu(imu, stamp, frame.rates)
                imu_pub.publish(imu)
                if frame.odom is not None:
                    odom = Odometry()
                    populate_odom(odom, stamp, frame.odom)
                    odom_pub.publish(odom)
            if frame.scan is not None:
                tf.sendTransform(dynamic)
                truth_pub.publish(pose)
                laser_pub.publish(laser)
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
