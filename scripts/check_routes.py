#!/usr/bin/env python3
"""Run the v1 turn suite on the host. A failed trial keeps its own log and snapshot."""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.provenance import snapshot_code, write_json
from ugv_route_planning.experiments.route_suite import (
    CASES, NOISE_CASES, calibration_window, check_noise, measure, noise_summary,
    scenario_data, validate_pairs,
)

CONTAINER = "isaac-lab-base-vkr-3-0-0"
BASE = ROOT/"assets/agro-field-v1/scenario.json"


def prepare(noise):
    runs = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"
    out = Path(tempfile.mkdtemp(prefix="noise-v1-" if noise else "routes-v1-", dir=runs))
    print(out, flush=True)
    image = subprocess.check_output(["docker", "inspect", "--format", "{{.Image}}", CONTAINER], text=True)
    write_json(out/"metadata.json", dict(image=image.strip(), **snapshot_code(ROOT, out, Path(__file__))))
    for route in ("east", "west"):
        write_json(out/(route+".json"), scenario_data(json.loads(BASE.read_text()), route))
    return out


def launch(out, case):
    target = "/workspace/research-data/runs/"+out.name
    args = ["docker", "exec", "-w", "/workspace/isaaclab", CONTAINER, "./isaaclab.sh", "-p",
            "/workspace/ugv-route-planning/scripts/run_agro_field.py",
            "--field", "/workspace/research-data/assets/agro-field-v1-preview/field.usda",
            "--scenario", f"{target}/{case.route}.json", "--output-dir", f"{target}/{case.name}",
            "--device", "cpu", "--viz", "none", "--contacts", "--pose-source", "odometry",
            "--bias-deg-s", "0.1", "--obstacle-response", case.response, "--fixture", case.fixture]
    if case.noise_seed is not None:
        args.extend(["--gyro-profile", "noise", "--gyro-noise-seed", str(case.noise_seed)])
    with (out/(case.name+".log")).open("x") as stream:
        code = subprocess.run(args, stdout=stream, stderr=subprocess.STDOUT).returncode
    (out/(case.name+".exit")).write_text(str(code)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--noise-sweep", action="store_true",
                        help="Both detours with a shared control per route and gyro seeds 42–46")
    parser.add_argument("--audit", type=Path, help="Recheck an existing group offline, read-only")
    args = parser.parse_args()
    out = args.audit or prepare(args.noise_sweep)
    records = {}
    controls = {}
    for case in NOISE_CASES if args.noise_sweep else CASES:
        name = case.name
        print("Starting", name, flush=True)
        if not args.audit:
            launch(out, case)
        try:
            code = int((out/(name+".exit")).read_text())
            run, = (out/name).glob("*Z")
            record = measure(run, case, out/(case.route+".json"))
            if args.noise_sweep:
                window = calibration_window(run)
                if case.noise_seed is None:
                    controls[case.route] = window
                else:
                    check_noise(controls[case.route], window, case.noise_seed)
            record["passed"] = record["passed"] and code == 0
            records[name] = record
            if not args.audit:
                write_json(out/(name+".result.json"), record)
            print(record["run"], record["status"], record["passed"], record["goal_error_m"], flush=True)
        except (ValueError, KeyError, OSError) as exc:
            print(f"{name}: {exc}", file=sys.stderr, flush=True)
    if args.noise_sweep:
        summary = noise_summary(records)
        if args.audit:
            if (json.loads((out/"audit.json").read_text()) != records
                    or json.loads((out/"summary.json").read_text()) != summary):
                raise ValueError("Saved noise sweep differs from replay")
            print(json.dumps(summary, indent=2, allow_nan=False))
        else:
            write_json(out/"summary.json", summary)
    else:
        validate_pairs(records)
    if not args.audit:
        write_json(out/"audit.json", records)
    if not all(record["passed"] for record in records.values()):
        raise SystemExit("Unexpected navigation outcome, inspect individual results")
    print("Verified", len(records), "runs in", out)


if __name__ == "__main__":
    main()
