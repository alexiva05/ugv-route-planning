#!/usr/bin/env python3
"""Generate synthetic XY scans for ROS tests from a recorded trajectory, without Isaac."""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.reference import synthesize


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--scenario", type=Path, default=ROOT/"assets/agro-field-v0/scenario.json")
    args = parser.parse_args()
    scenario = Scenario.load(args.scenario)
    with args.trajectory.open(encoding="utf-8") as rows, args.output.open("x", encoding="utf-8") as dest:
        print(synthesize(scenario, rows, dest))


if __name__ == "__main__":
    main()
