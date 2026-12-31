#!/usr/bin/env python3
"""Score complete v1 suites from raw recordings. Never overwrite an earlier analysis."""
import argparse
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.provenance import sha, snapshot_code, write_json
from ugv_route_planning.experiments.route_metrics import score_group, summarize
from ugv_route_planning.localization.scan_stability import MAX_CHANGE_M, MIN_COMMON


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("groups", type=Path, nargs="+")
    parser.add_argument("--save", action="store_true", help="Save a fresh report and code in research-data")
    args = parser.parse_args()
    rows = [row for folder in args.groups for row in score_group(folder)]
    report = dict(summary=summarize(rows), runs=rows, calibration=dict(max_change_m=MAX_CHANGE_M,
                  min_common=MIN_COMMON), audits={p.name: sha(p/"audit.json") for p in args.groups})
    if args.save:
        runs = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"
        out = Path(tempfile.mkdtemp(prefix="metrics-v1-", dir=runs))
        write_json(out/"metadata.json", dict(python=sys.version, **snapshot_code(ROOT, out, Path(__file__))))
        write_json(out/"metrics.json", report)
        print(out)
    print(json.dumps(report["summary"] if args.save else report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
