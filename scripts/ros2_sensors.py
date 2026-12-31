#!/usr/bin/env python3
"""Follow or replay a 60 Hz Stage 3 run in ROS 2. No robot command topics."""
import argparse
import sys
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.sensor_replay import read_run
from ugv_route_planning.ros2.bridge import publish_frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--follow", action="store_true", help="Follow an active --live-sensors run")
    parser.add_argument("--check", action="store_true", help="Validate the entire run without ROS")
    parser.add_argument("--clock", action="store_true", help="Publish /clock in an isolated domain")
    parser.add_argument("--tail", type=int, help="Publish only the last N physics steps after full integration")
    parser.add_argument("--wait", action="store_true", help="Wait for scan, pose, IMU, odom and enabled clock subscribers")
    args = parser.parse_args()
    if args.follow:
        if args.tail is not None or args.check:
            parser.error("--follow cannot be combined with --tail or --check")
        publish_frames(read_run(args.run, follow=True), follow=True,
                       clock_enabled=args.clock, sensors=True, wait=args.wait)
        return
    if args.tail is not None and args.tail <= 0:
        parser.error("--tail must be positive")
    # Validate all inputs before publishing anything. Full playback uses bounded memory.
    tail = deque(maxlen=args.tail or 0)
    scans = odom = last_scan = 0
    for count, frame in enumerate(read_run(args.run), 1):
        tail.append(frame)
        if frame.scan:
            scans += 1
            last_scan = count
        odom += frame.odom is not None
    print(f"{count} gyro, {odom} odom, {scans} scans, {count-last_scan} steps after last scan, "
          f"last stamp {frame.stamp_ns} ns", flush=True)
    if not args.check:
        publish_frames(tail if args.tail else read_run(args.run), clock_enabled=args.clock,
                       sensors=True, wait=args.wait)


if __name__ == "__main__":
    main()
