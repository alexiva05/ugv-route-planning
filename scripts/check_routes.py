#!/usr/bin/env python3
"""Run a v1 navigation suite on the host. Each trial keeps its own log and snapshot."""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.provenance import snapshot_code, write_json
from ugv_route_planning.experiments.crossing import (
    CROSSING_CASES, TRACK_CASES, check_crossing, validate_crossing, validate_tracking,
)
from ugv_route_planning.experiments.route_suite import (
    CASES, LANE_CASES, NOISE_CASES, calibration_window, check_noise, lane_observations,
    measure, noise_summary, scenario_data, validate_lane, validate_pairs,
)

CONTAINER = "isaac-lab-base-vkr-3-0-0"
BASE = ROOT/"assets/agro-field-v1/scenario.json"
LIVE_CASES = {f"{suite}/{case.name}": case for suite, cases in (
    ("tracking", TRACK_CASES), ("crossing", CROSSING_CASES), ("lane", LANE_CASES), ("routes", CASES), ("noise", NOISE_CASES)
) for case in cases}


def prepare(prefix, cases):
    runs = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"
    out = Path(tempfile.mkdtemp(prefix=prefix+"-v1-", dir=runs))
    print(out, flush=True)
    image = subprocess.check_output(["docker", "inspect", "--format", "{{.Image}}", CONTAINER], text=True)
    write_json(out/"metadata.json", dict(image=image.strip(), **snapshot_code(ROOT, out, Path(__file__))))
    for route in sorted({case.route for case in cases}):
        write_json(out/(route+".json"), scenario_data(json.loads(BASE.read_text()), route))
    return out


def command(out, case, live=False):
    target = "/workspace/research-data/runs/"+out.name
    args = ["docker", "exec", "-w", "/workspace/isaaclab", CONTAINER, "./isaaclab.sh", "-p",
            "/workspace/ugv-route-planning/scripts/run_agro_field.py",
            "--field", "/workspace/research-data/assets/agro-field-v1-preview/field.usda",
            "--scenario", f"{target}/{case.route}.json", "--output-dir", f"{target}/{case.name}",
            "--device", "cpu", "--viz", "kit" if live else "none", "--contacts", "--pose-source", "odometry",
            "--bias-deg-s", "0.1", "--obstacle-response", case.response, "--fixture", case.fixture]
    if case.noise_seed is not None:
        args.extend(["--gyro-profile", "noise", "--gyro-noise-seed", str(case.noise_seed)])
    if case.route == "lane":
        args.append("--lidar-surfaces")
    if case.temporary:
        args.append("--temporary-lane")
    if case.motion:
        args.extend(["--lane-motion", case.motion])
    if live:
        args.extend(["--render", "--draw-navigation", "--live-sensors"])
    return args


def launch(out, case, live=False):
    args = command(out, case, live)
    with (out/(case.name+".log")).open("x") as stream:
        code = subprocess.run(args, stdout=stream, stderr=subprocess.STDOUT).returncode
    (out/(case.name+".exit")).write_text(str(code)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    suite = parser.add_mutually_exclusive_group()
    suite.add_argument("--noise-sweep", action="store_true",
                       help="Both detours with a shared control per route and gyro seeds 42–46")
    suite.add_argument("--lane", action="store_true", help="Clear, stationary and temporary lane obstruction")
    suite.add_argument("--tracking", action="store_true", help="Paired wait and track lane trials")
    suite.add_argument("--crossing", action="store_true", help="Fixed and moving kinematic cylinders")
    suite.add_argument("--live", choices=LIVE_CASES, metavar="SUITE/CASE",
                       help="New closed-loop Kit run paced by simulation time, e.g. lane/temporary")
    parser.add_argument("--audit", type=Path, help="Recheck an existing group offline, read-only")
    args = parser.parse_args()
    if args.live and args.audit:
        parser.error("--live starts a new simulation and cannot be used with --audit")
    prefix, cases = ("routes", CASES)
    if args.noise_sweep:
        prefix, cases = "noise", NOISE_CASES
    elif args.lane:
        prefix, cases = "lane", LANE_CASES
    elif args.tracking:
        prefix, cases = "tracking", TRACK_CASES
    elif args.crossing:
        prefix, cases = "crossing", CROSSING_CASES
    elif args.live:
        prefix, cases = "live", (LIVE_CASES[args.live],)
    out = args.audit or prepare(prefix, cases)
    records = {}
    controls = {}
    for case in cases:
        name = case.name
        print("Starting", name, flush=True)
        if not args.audit:
            launch(out, case, live=bool(args.live))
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
            if case.route == "lane" and not case.motion:
                record["cylinder_scans"] = lane_observations(run, case)
            if case.motion:
                check_crossing(run, case, record)
            if args.live:
                result = json.loads((run/"result.json").read_text())
                if result["overlay_frames"] != result["lidar"]["scans"]:
                    raise ValueError("Missing LiDAR overlay frames")
            record["passed"] = record["passed"] and code == int(case.expected_status != "goal_reached")
            records[name] = record
            if not args.audit:
                write_json(out/(name+".result.json"), record)
            print(record["run"], record["status"], record["passed"], record["goal_error_m"], flush=True)
        except (ValueError, KeyError, OSError) as exc:
            print(f"{name}: {exc}", file=sys.stderr, flush=True)
    if args.live:
        if not records:
            raise SystemExit(f"Live run failed, inspect {out}")
    elif args.noise_sweep:
        summary = noise_summary(records)
        if args.audit:
            if (json.loads((out/"audit.json").read_text()) != records
                    or json.loads((out/"summary.json").read_text()) != summary):
                raise ValueError("Saved noise sweep differs from replay")
            print(json.dumps(summary, indent=2, allow_nan=False))
        else:
            write_json(out/"summary.json", summary)
    elif args.lane or args.crossing or args.tracking:
        if args.tracking:
            validate_tracking(records, out)
        elif args.lane:
            validate_lane(records)
        else:
            validate_crossing(records)
        if args.audit and json.loads((out/"audit.json").read_text()) != records:
            raise ValueError("Saved lane results differ from replay")
    else:
        validate_pairs(records)
    if not args.audit:
        write_json(out/"audit.json", records)
    if not all(record["passed"] for record in records.values()):
        raise SystemExit("Unexpected navigation outcome, inspect individual results")
    print("Verified", len(records), "runs in", out)


if __name__ == "__main__":
    main()
