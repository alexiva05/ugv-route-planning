#!/usr/bin/env python3
"""Evaluate stationary Z gyro calibration on completed 60 Hz Isaac runs."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.gyro_calibration import replay

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    print(json.dumps([{"run": run.name, **replay(run)} for run in args.runs],
                     indent=2, allow_nan=False))
