#!/usr/bin/env python3
"""Run A* and a clearly-labelled kinematic controller smoke test (not Isaac)."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ugv_route_planning.experiments.kinematic import run_kinematic
from ugv_route_planning.experiments.provenance import SOURCE_COMMIT
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.scenario import Scenario


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path, default=ROOT/"assets/agro-field-v0/scenario.json")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--resolution", type=float, default=0.1)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    scenario = Scenario.load(args.scenario)
    plan = plan_route(scenario, args.resolution)
    (args.output_dir/"plan.json").write_text(json.dumps(plan.as_dict(scenario), indent=2)+"\n")
    result = run_kinematic(scenario, plan, args.output_dir)
    result["base_commit"] = SOURCE_COMMIT
    result["scenario_sha256"] = hashlib.sha256(args.scenario.read_bytes()).hexdigest()
    (args.output_dir/"result.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))
    return 0 if result["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
