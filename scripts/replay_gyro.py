#!/usr/bin/env python3
"""Replay 10 Hz PhysX poses as an ideal virtual gyro. No ROS or Isaac dependency."""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.drive import MotionCommand
from ugv_route_planning.experiments.gyro_comparison import Comparison
from ugv_route_planning.experiments.provenance import sha, write_json
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.lidar import PERIOD_NS
from ugv_route_planning.sensors.recording import read_scans


def replay(run, output, bias):
    scenario_path = run/"scene_copy/scenario.json"
    scenario = Scenario.load(scenario_path)
    result = json.loads((run/"result.json").read_text())
    metadata = json.loads((run/"metadata.json").read_text())
    if (not result["physics_executed"] or metadata["lidar"]["source"] != "physx_raycast_all"
            or metadata["scenario_sha256"] != sha(scenario_path)):
        raise ValueError("Expected PhysX scans and matching scenario")
    output.mkdir(parents=True, exist_ok=False)
    with (run/"trajectory.csv").open() as csv_file, (run/"scans.jsonl").open() as log, \
            (output/"gyro.csv").open("x", newline="") as out:
        if json.loads(log.readline())["source"] != "physx_raycast_all":
            raise ValueError("Expected a recorded, not analytic, scan stream")
        log.seek(0)
        rows = csv.DictReader(csv_file)
        if float(next(rows)["sim_s"]) != 0:
            raise ValueError("Missing spawn row")
        q = (0, 0, math.sin(scenario.yaw/2), math.cos(scenario.yaw/2))
        comparison = Comparison(out, scenario, q, PERIOD_NS/1e9, bias)
        for scan in read_scans(log):
            row = next(rows, None)
            if row is None or round(float(row["sim_s"])*1e9) != scan.stamp_ns:
                raise ValueError("CSV and scan timestamps differ")
            if tuple(float(row[k]) for k in ("x_m","y_m","z_m")) != scan.truth[:3]:
                raise ValueError("CSV and scans are from different runs")
            command = MotionCommand(float(row["forward_command_mps"]), float(row["yaw_command_rad_s"]))
            comparison.step(scan.stamp_ns, command, scan.truth)
        if comparison.n != result["lidar"]["scans"]:
            raise ValueError("Scan count disagrees with result.json")
    data = {"mode":"replay_10hz_synthetic_gyro", "run":run.name,
            "input_sha256":{p:sha(run/p) for p in ("scans.jsonl","trajectory.csv","scene_copy/scenario.json")},
            **comparison.config, **comparison.summary()}
    write_json(output/"summary.json", data)
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--bias-deg-s", type=float, default=0.0)
    args = parser.parse_args()
    print(json.dumps(replay(args.run, args.output, args.bias_deg_s), indent=2))
