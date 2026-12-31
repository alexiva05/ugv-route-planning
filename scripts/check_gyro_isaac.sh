#!/usr/bin/env bash
# Host-side passive gyro regression, using a previously verified LiDAR run.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
reference=${1:-"$runs/agro_field_classical/20261229T174943_232078Z"}
python3 -B scripts/ros2_scans.py "$reference/scans.jsonl" --check
out=$(mktemp -d "$runs/gyro-ab-XXXXXXXX")
echo "Gyro runs: $out"
run_case() {
    docker exec -w /workspace/isaaclab isaac-lab-base-vkr-3-0-0 \
        ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
        --viz none --device cpu --lidar --gyro --bias-deg-s "$2" \
        --output-dir "/workspace/research-data/runs/$(basename "$out")/$1"
    for file in plan.json trajectory.csv scans.jsonl; do
        cmp "$reference/$file" "$out/$1"/*/"$file"
    done
}
run_case ideal 0
run_case biased 0.1
python3 -B - "$out" "$reference" <<'PY'
import csv
import json
import math
import sys
from pathlib import Path

root, reference = map(Path, sys.argv[1:])
def load(run, name):
    return json.loads((run/name).read_text())

def require(ok, message):
    if not ok:
        raise SystemExit(message)

ref = load(reference, "result.json")
require(ref["success"] and ref["physics_executed"], "Invalid reference")
expected = round(ref["elapsed_sim_s"]*60)
cases = []
for name, bias in (("ideal", 0.0), ("biased", 0.1)):
    run, = (root/name).iterdir()
    meta = load(run, "metadata.json")
    result = load(run, "result.json")
    require(result["success"] and result["physics_executed"] and result["source_scene_unchanged"],
            f"Failed run: {run}")
    require(meta["gyro_comparison"]["gyro_bias_deg_s"] == bias and
            math.isclose(meta["physics_dt_s"], 1/60), "Wrong bias or physics step")
    stats = result["gyro_comparison"]
    require(stats["samples"] == expected and result["lidar"] == ref["lidar"], "Wrong sample count")
    cases.append((run, stats))
(a, clean), (b, biased) = cases
require(clean["commands"] == biased["commands"], "Bias affected command-only estimates")
with (a/"gyro.csv").open() as left, (b/"gyro.csv").open() as right:
    n = 0
    sums = [0.0, 0.0]
    for n, pair in enumerate(zip(csv.DictReader(left), csv.DictReader(right), strict=True), 1):
        for i, row in enumerate(pair):
            require(int(row["stamp_ns"]) == round(n*(1/60)*1e9), f"Timing error at {n}")
            require(all(math.isfinite(float(x)) for x in row.values()), f"Nonfinite sample at {n}")
            sums[i] += float(row["gyro_error_m"])**2
        difference = float(pair[1]["wz_rad_s"]) - float(pair[0]["wz_rad_s"])
        require(math.isclose(difference, math.radians(0.1), abs_tol=1e-10), f"Wrong bias at {n}")
    require(n == expected and n > 0, "Incomplete gyro logs")
    for total, stats in zip(sums, (clean, biased)):
        require(math.isclose(math.sqrt(total/n), stats["gyro"]["rmse_xy_m"]), "Wrong RMSE")
print(f"XY RMSE (m): commands={clean['commands']['rmse_xy_m']:.5f}, "
      f"ideal={clean['gyro']['rmse_xy_m']:.5f}, bias=+0.1 deg/s: {biased['gyro']['rmse_xy_m']:.5f}")
print(f"GYRO PASS: {n} samples per run at 60 Hz. Plan, trajectory and scans match reference.")
PY
