"""Receive the last 50 scans and the corresponding IMU, odometry and clock via DDS."""
import math
import subprocess
import sys
import time
from collections import deque
from functools import partial
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan

from ugv_route_planning.experiments.sensor_replay import STRIDE, read_run


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def verify(run):
    recent = deque(read_run(run), maxlen=51*STRIDE)
    last_scan = max(i for i, f in enumerate(recent) if f.scan)
    tail = len(recent) - last_scan - 1
    n = 50*STRIDE + tail
    frames = {f.stamp_ns: f for f in list(recent)[-n:]}
    scans = {t for t, f in frames.items() if f.scan}
    require(len(frames) == n and len(scans) == 50 and all(f.odom for f in frames.values()),
            "Need 50 complete scan intervals after gyro calibration")
    expected = {"imu": set(frames), "odom": set(frames), "clock": set(frames),
                "scan": scans, "ground_truth": scans}
    seen = {key: set() for key in expected}

    def receive(key, msg):
        stamp = msg.clock if key == "clock" else msg.header.stamp
        t = stamp.sec * 10**9 + stamp.nanosec
        require(t in expected[key] and t not in seen[key], f"Unexpected {key} stamp {t}")
        frame = frames[t]
        if key == "imu":
            w = msg.angular_velocity
            require(msg.header.frame_id == "sim_base_link" and (w.x, w.y, w.z) == frame.rates
                    and msg.orientation_covariance[0] == msg.linear_acceleration_covariance[0] == -1.,
                    f"Wrong raw gyro at {t}")
        elif key == "odom":
            est = frame.odom
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            v = msg.twist.twist
            require((msg.header.frame_id, msg.child_frame_id) == ("sim_world", "sim_base_link")
                    and (p.x, p.y, p.z) == (est.pose.x, est.pose.y, 0.)
                    and (q.x, q.y, q.z, q.w) == (0., 0., math.sin(est.pose.yaw/2), math.cos(est.pose.yaw/2))
                    and (v.linear.x, v.angular.z) == (est.forward, est.yaw_rate), f"Wrong odom at {t}")
        elif key == "scan":
            require(msg.header.frame_id == "sim_laser" and len(msg.ranges) == len(frame.scan.ranges_m)
                    and all(v == math.inf if r is None else math.isclose(r, v, abs_tol=1e-5)
                            for v, r in zip(msg.ranges, frame.scan.ranges_m)), f"Wrong lidar at {t}")
        elif key == "ground_truth":
            p = msg.pose.position
            require(msg.header.frame_id == "sim_world" and (p.x, p.y, p.z) == frame.scan.truth[:3],
                    f"Wrong reference pose at {t}")
        seen[key].add(t)

    rclpy.init(args=[])
    node = rclpy.create_node("ugv_sensor_check")
    proc = None
    try:
        for key, kind in (("imu", Imu), ("odom", Odometry), ("clock", Clock),
                          ("scan", LaserScan), ("ground_truth", PoseStamped)):
            topic = "/clock" if key == "clock" else "/ugv_sim/" + key
            qos = qos_profile_sensor_data if key in ("imu", "scan") else 100
            node.create_subscription(kind, topic, partial(receive, key), qos)
        proc = subprocess.Popen([sys.executable, "scripts/ros2_sensors.py", str(run),
                                 "--tail", str(n), "--clock", "--wait"])
        deadline = time.monotonic() + 25
        while True:
            status = proc.poll()
            require(status in (None, 0), f"Publisher exited with code {status}")
            if status == 0 and seen == expected:
                break
            if time.monotonic() > deadline:
                missing = {k: len(v - seen[k]) for k, v in expected.items()}
                raise TimeoutError(f"Publisher status {status}, missing {missing}")
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if proc is not None and proc.poll() is None:
            proc.kill()
            proc.wait(timeout=3)
        node.destroy_node()
        rclpy.try_shutdown()
    print(f"ROS 2 SYNC PASS: {n} IMU, odom and clock, 50 scans and poses, "
          f"{tail} steps after last scan, publisher exit=0")


if __name__ == "__main__":
    verify(Path(sys.argv[1]))
