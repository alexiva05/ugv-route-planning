#!/usr/bin/env python3
"""Replay or follow a simulation scan log. Use --check to validate without ROS 2."""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.ros2.bridge import publish
from ugv_route_planning.sensors.recording import read_scans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--follow", action="store_true", help="Read a growing log at producer speed")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--clock", action="store_true", help="Also publish /clock in an isolated ROS domain")
    mode.add_argument("--check", action="store_true", help="Validate only, no ROS required")
    args = parser.parse_args()
    with args.log.open(encoding="utf-8") as stream:
        scans = read_scans(stream, follow=args.follow)
        if args.check:
            count = hits = 0
            for scan in scans:
                count += 1
                hits += sum(r is not None for r in scan.ranges_m)
            print(f"{count} scans, {hits} valid returns, last stamp {scan.stamp_ns} ns")
        else:
            try:
                publish(scans, args.follow, args.clock)
            except ModuleNotFoundError as exc:
                parser.error(f"{exc}. Source the ROS 2 environment or use --check.")


if __name__ == "__main__":
    main()
