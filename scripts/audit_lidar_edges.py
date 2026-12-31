#!/usr/bin/env python3
"""Compare --lidar-surfaces recordings to the planar reference, without Isaac."""
import argparse
import json
import platform
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.lidar_edges import audit_run
from ugv_route_planning.experiments.provenance import snapshot_code, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path, help="New directory for audit and snapshot")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    write_json(args.output/"metadata.json", dict(python=platform.python_version(),
                                                 **snapshot_code(ROOT, args.output, Path(__file__))))
    data = audit_run(args.run)
    write_json(args.output/"edges.json", data)
    print(json.dumps({k: v for k, v in data.items() if k != "events"}, indent=2))


if __name__ == "__main__":
    main()
