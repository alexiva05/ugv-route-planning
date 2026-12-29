#!/usr/bin/env bash
# Run from the UGV checkout. Pass the PhysX scans.jsonl file as the only argument.
set -euo pipefail
repo=$(git rev-parse --show-toplevel)
log=$(realpath -e "${1:?Pass the path to the PhysX scans.jsonl file}")
test -f "$repo/scripts/ros2_scans.py" && test -f "$log" || { echo "Check repo and scan path" >&2; exit 1; }
python3 -B "$repo/scripts/ros2_scans.py" "$log" --check
docker run --rm -i --network none \
  -e ROS_DOMAIN_ID=73 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/ugv/src \
  -v "$repo:/ugv:ro" -v "$log:/scans.jsonl:ro" -w /ugv \
  ros:jazzy-ros-base bash -ec '
    export PYTHONPATH=/ugv/src:$PYTHONPATH
    python3 -m unittest discover -s tests -p test_ros2_scans.py -v
    exec python3 -u -
  ' <<'PY'
import json
import math
import subprocess
import sys
import time
from itertools import islice
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from ugv_route_planning.sensors.recording import ScanWriter, read_scans

log = Path("/scans.jsonl")
with log.open() as stream:
    if json.loads(stream.readline())["source"] != "physx_raycast_all":
        raise RuntimeError("Expected PhysX scans")
    stream.seek(0)
    expected = {s.stamp_ns: s for s in islice(read_scans(stream), 50)}

# The full input was checked on the host. Replay a bounded log inside the
# disposable container so the publisher reaches EOF and shuts down normally.
clip = Path("/tmp/ugv-smoke.jsonl")
with clip.open("x", encoding="utf-8") as dest:
    writer = ScanWriter(dest, "physx_raycast_all")
    for scan in expected.values():
        writer.append(scan)
    writer.finish()

def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec

def xyz(v):
    return (v.x, v.y, v.z)

def xyzw(v):
    return (*xyz(v), v.w)

def require(ok, message):
    if not ok:
        raise RuntimeError(message)

seen = {k: set() for k in ("scan", "truth", "tf", "clock", "static")}
def on_scan(m):
    t = ns(m.header.stamp)
    ref = expected[t]
    require(m.header.frame_id == "sim_laser" and len(m.ranges) == 360, "Bad scan frame/size")
    require(math.isclose(m.scan_time, 0.1, abs_tol=1e-6), "Bad scan period")
    for value, distance in zip(m.ranges, ref.ranges_m, strict=True):
        ok = value == math.inf if distance is None else math.isclose(value, distance, abs_tol=1e-5)
        require(ok, f"Wrong range at {t}")
    seen["scan"].add(t)

def on_pose(m):
    t = ns(m.header.stamp)
    require(m.header.frame_id == "sim_world", "Wrong pose frame")
    require(xyz(m.pose.position) + xyzw(m.pose.orientation) == expected[t].truth, "Wrong pose")
    seen["truth"].add(t)

def on_tf(m, static=False):
    for tr in m.transforms:
        t = ns(tr.header.stamp)
        pair = tr.header.frame_id, tr.child_frame_id
        pose = xyz(tr.transform.translation) + xyzw(tr.transform.rotation)
        if static:
            require(pair == ("sim_base_link", "sim_laser"), "Wrong static frames")
            require(pose == (0,0,0.15,0,0,0,1), "Wrong sensor mount")
            seen["static"].add(t)
        else:
            require(pair == ("sim_world", "sim_base_link"), "Wrong dynamic frames")
            require(pose == expected[t].truth, "Wrong dynamic transform")
            seen["tf"].add(t)

rclpy.init(args=[])
node = rclpy.create_node("ugv_scan_check")
node.create_subscription(LaserScan, "/ugv_sim/scan", on_scan, qos_profile_sensor_data)
node.create_subscription(PoseStamped, "/ugv_sim/ground_truth", on_pose, 10)
node.create_subscription(TFMessage, "/tf", on_tf, 100)
node.create_subscription(TFMessage, "/tf_static", lambda m: on_tf(m, True),
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(Clock, "/clock", lambda m: seen["clock"].add(ns(m.clock)), 10)
proc = None
window = None
try:
    proc = subprocess.Popen([sys.executable, "scripts/ros2_scans.py", str(clip), "--clock"])
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        status = proc.poll()
        require(status in (None, 0), f"Publisher exited with code {status}")
        if status == 0 and window is not None:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
        if window is not None or not seen["static"]:
            continue
        matched = seen["scan"] & seen["clock"] & seen["tf"] & seen["truth"]
        if not matched:
            continue
        last = max(matched)
        first = last - 19*100_000_000
        if all(first + k*100_000_000 in matched for k in range(20)):
            if math.dist(expected[first].truth[:2], expected[last].truth[:2]) > 0.001:
                window = first, last
    else:
        counts = {k: len(v) for k,v in seen.items()}
        raise TimeoutError(f"ROS check incomplete: window={window}, publisher={proc.poll()}, received={counts}")
finally:
    # Forced cleanup is reserved for a failed or interrupted test.
    if proc is not None and proc.poll() is None:
        proc.kill()
        proc.wait(timeout=3)
    node.destroy_node()
    rclpy.try_shutdown()

first, last = window
print(f"ROS 2 PASS: 20 consecutive scans at 10 Hz, TF, static TF, pose, clock. "
      f"t={first/1e9:.1f}..{last/1e9:.1f}s, publisher exit=0")
PY
