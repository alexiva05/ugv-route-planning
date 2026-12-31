#!/usr/bin/env python3
"""Measure Z gyro calibration on known signals without Isaac or ROS 2."""
import argparse
import json
import platform
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ugv_route_planning.experiments.gyro_conditions import calibration_suite
from ugv_route_planning.experiments.provenance import snapshot_code, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, help="New directory for results and code snapshot")
    out = parser.parse_args().output_dir
    if out:
        out.mkdir(parents=True, exist_ok=False)
        write_json(out/"metadata.json", dict(python=platform.python_version(),
                                             **snapshot_code(ROOT, out, Path(__file__))))
    results = calibration_suite()
    if out:
        write_json(out/"result.json", results)
    print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
