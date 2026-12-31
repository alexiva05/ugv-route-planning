#!/usr/bin/env bash
# Host-side A/B test in the running GA container. Never overwrite a previous run.
set -euo pipefail

cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
out=$(mktemp -d "$runs/lidar-ab-XXXXXXXX")
echo "A/B runs: $out"
run_case() {
    local group=$1
    shift
    docker exec -w /workspace/isaaclab isaac-lab-base-vkr-3-0-0 \
        ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
        --viz none --device cpu --output-dir "/workspace/research-data/runs/$(basename "$out")/$group" "$@"
}

run_case baseline
run_case lidar --lidar
cmp "$out"/baseline/*/plan.json "$out"/lidar/*/plan.json
cmp "$out"/baseline/*/trajectory.csv "$out"/lidar/*/trajectory.csv
python3 scripts/ros2_scans.py "$out"/lidar/*/scans.jsonl --check
python3 - "$out" <<'PY'
import csv
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
for group in ("baseline", "lidar"):
    run, = (root/group).iterdir()
    result = json.loads((run/"result.json").read_text())
    if not (result["success"] and result["physics_executed"] and result["source_scene_unchanged"]):
        raise SystemExit(f"Failed {group}: {result}")
    if (run/"scans.jsonl").exists() != (group == "lidar"):
        raise SystemExit("Unexpected scan file state")
with (run/"trajectory.csv").open() as csv_file, (run/"scans.jsonl").open() as log:
    if json.loads(next(log))["source"] != "physx_raycast_all":
        raise SystemExit("Expected live PhysX scans")
    rows = csv.DictReader(csv_file)
    next(rows)  # spawn
    n = 0
    for row in rows:
        stamp = round(float(row["sim_s"])*1e9)
        if stamp % 100_000_000:  # last fractional step
            continue
        scan = json.loads(next(log))
        n += 1
        if n == 1 and not all(abs((scan["ranges_m"][i] or 0)-1.0) < 0.03 for i in (90,270)):
            raise SystemExit("Expected beds at 1 m on both sides at spawn")
        xyz = [float(row[k]) for k in ("x_m","y_m","z_m")]
        if stamp != scan["stamp_ns"] or xyz != scan["truth"][:3]:
            raise SystemExit(f"Pose or time mismatch at {stamp}")
    if n != result["lidar"]["scans"] or json.loads(next(log)) != result["lidar"]:
        raise SystemExit("Wrong scan count or summary")
print(f"A/B passed, {n} synchronized scans. Log: {run/'scans.jsonl'}")
PY
