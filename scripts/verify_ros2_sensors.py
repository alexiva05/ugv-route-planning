"""Compare DDS messages with a recorded reference, in replay or during an Isaac run."""
import argparse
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

from ugv_route_planning.experiments.sensor_replay import HZ, STRIDE, read_run


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def live_directory(root):
    print("Waiting for new Isaac run", flush=True)
    deadline = time.monotonic() + 180
    while time.monotonic() < deadline:
        dirs = [p for p in root.iterdir() if p.is_dir()]
        if dirs:
            require(len(dirs) == 1, "Expected a unique live run")
            require(not (dirs[0]/"result.json").exists(), "Already finished before subscription")
            return dirs[0]
        time.sleep(0.05)
    raise TimeoutError("No Isaac run directory")


def verify(run, live=None):
    if live:
        # Only the verifier has a reason to read expected values from the previous run.
        frames = {f.stamp_ns: f for f in read_run(run)}
        n = len(frames)
        tail = n % STRIDE
    else:
        recent = deque(read_run(run), maxlen=51*STRIDE)
        last_scan = max(i for i, f in enumerate(recent) if f.scan)
        tail = len(recent) - last_scan - 1
        n = 50*STRIDE + tail
        frames = {f.stamp_ns: f for f in list(recent)[-n:]}
        require(len(frames) == n and all(f.odom for f in frames.values()),
                "Need 50 complete scan intervals after gyro calibration")
    scans = {t for t, f in frames.items() if f.scan}
    odom = {t for t, f in frames.items() if f.odom}
    expected = {"imu": set(frames), "odom": odom, "clock": set(frames),
                "scan": scans, "ground_truth": scans}
    checkpoints = {2, 60, 120, 180} if live else set()
    online = {key: set() for key in expected}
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
        if live and t in check_stamps:
            require(not (source/"result.json").exists(), "Missed live checkpoint")
            online[key].add(t)
            if all(t in values for values in online.values()):
                print(f"Live DDS at t={t/1e9:.0f} s, all five topics received", flush=True)

    check_stamps = {t * 10**9 for t in checkpoints}
    rclpy.init(args=[])
    node = rclpy.create_node("ugv_sensor_check")
    proc = None
    try:
        for key, kind in (("imu", Imu), ("odom", Odometry), ("clock", Clock),
                          ("scan", LaserScan), ("ground_truth", PoseStamped)):
            topic = "/clock" if key == "clock" else "/ugv_sim/" + key
            qos = qos_profile_sensor_data if key in ("imu", "scan") else 100
            node.create_subscription(kind, topic, partial(receive, key), qos)
        source = live_directory(live) if live else run
        mode = ["--follow"] if live else ["--tail", str(n)]
        proc = subprocess.Popen([sys.executable, "scripts/ros2_sensors.py", str(source),
                                 *mode, "--clock", "--wait"])
        deadline = time.monotonic() + (600 if live else 25)
        while True:
            status = proc.poll()
            require(status in (None, 0), f"Publisher exited with code {status}")
            if status == 0 and seen == expected:
                break
            if status == 0:
                deadline = min(deadline, time.monotonic() + 3)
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
    if live:
        require(all(v == check_stamps for v in online.values()), "Missing live checkpoints")
        require(n - len(odom) == HZ, "Wrong odometry start")
        print(f"ROS 2 LIVE PASS: {n} IMU and clock, {len(odom)} odom, {len(scans)} scans and poses, "
              f"{tail} steps after last scan, publisher exit=0")
    else:
        print(f"ROS 2 SYNC PASS: {n} IMU, odom and clock, 50 scans and poses, "
              f"{tail} steps after last scan, publisher exit=0")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("--live", type=Path, help="Empty parent of the new Isaac run")
    args = parser.parse_args()
    verify(args.reference, args.live)
