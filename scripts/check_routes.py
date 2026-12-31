#!/usr/bin/env python3
"""Run the v1 turn suite on the host. A failed trial keeps its own log and snapshot."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.provenance import snapshot_code, write_json
from ugv_route_planning.experiments.route_suite import CASES, measure, scenario_data, validate_pairs

CONTAINER = "isaac-lab-base-vkr-3-0-0"
BASE = ROOT/"assets/agro-field-v1/scenario.json"


def main():
    runs = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"
    out = Path(tempfile.mkdtemp(prefix="routes-v1-", dir=runs))
    print(out, flush=True)
    target = "/workspace/research-data/runs/"+out.name
    image = subprocess.check_output(["docker", "inspect", "--format", "{{.Image}}", CONTAINER], text=True)
    write_json(out/"metadata.json", dict(image=image.strip(), **snapshot_code(ROOT, out, Path(__file__))))
    for route in ("east", "west"):
        write_json(out/(route+".json"), scenario_data(json.loads(BASE.read_text()), route))
    records = {}
    for case in CASES:
        name = case.name
        print("Starting", name, flush=True)
        args = ["docker", "exec", "-w", "/workspace/isaaclab", CONTAINER, "./isaaclab.sh", "-p",
                "/workspace/ugv-route-planning/scripts/run_agro_field.py",
                "--field", "/workspace/research-data/assets/agro-field-v1-preview/field.usda",
                "--scenario", f"{target}/{case.route}.json", "--output-dir", f"{target}/{name}",
                "--device", "cpu", "--viz", "none", "--contacts", "--pose-source", "odometry",
                "--bias-deg-s", "0.1", "--obstacle-response", case.response, "--fixture", case.fixture]
        with (out/(name+".log")).open("x") as stream:
            code = subprocess.run(args, stdout=stream, stderr=subprocess.STDOUT).returncode
        (out/(name+".exit")).write_text(str(code)+"\n")
        try:
            run, = (out/name).glob("*Z")
            record = measure(run, case, out/(case.route+".json"))
            record["passed"] = record["passed"] and code == 0
            records[name] = record
            write_json(out/(name+".result.json"), record)
            print(record["run"], record["status"], record["passed"], record["goal_error_m"], flush=True)
        except (ValueError, KeyError, OSError) as exc:
            print(f"{name}: {exc}", file=sys.stderr, flush=True)
    validate_pairs(records)
    write_json(out/"audit.json", records)
    print("Verified", len(records), "runs in", out)


if __name__ == "__main__":
    main()
