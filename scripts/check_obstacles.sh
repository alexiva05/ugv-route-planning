#!/usr/bin/env bash
# Compare actual stop, replan and blocked outcomes. Expect nonzero exit on a deliberate stop.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
reference=${1:-"$runs/field-v1-KWyDeZZS/odometry/20261230T221417_042736Z"}
container=isaac-lab-base-vkr-3-0-0
project=/workspace/ugv-route-planning
out=$(mktemp -d "$runs/obstacles-v1-XXXXXXXX")
echo "Obstacle comparison: $out"
cp scripts/{check_obstacles.sh,audit_pose_feedback.py} "$out/"
docker inspect --format '{{.Image}}' "$container" > "$out/image.txt"
run_case() {
    local name=$1 fixture=$2 response=$3 expected=$4 code=0
    echo "Starting $name"
    docker exec -w /workspace/isaaclab "$container" ./isaaclab.sh -p "$project/scripts/run_agro_field.py" \
        --field /workspace/research-data/assets/agro-field-v1-preview/field.usda \
        --scenario "$project/assets/agro-field-v1/scenario.json" \
        --viz none --device cpu --lidar --pose-source odometry --bias-deg-s 0.1 \
        --fixture "$fixture" --obstacle-response "$response" \
        --output-dir "/workspace/research-data/runs/${out##*/}/$name" \
        > "$out/$name.log" 2>&1 || code=$?
    echo "$code" > "$out/$name.exit"
    python3 - "$out/$name"/*Z/result.json "$expected" "$code" <<'PY'
import json, sys
from pathlib import Path
result = json.loads(Path(sys.argv[1]).read_text())
print(result["status"], result.get("navigation_events", []))
success = sys.argv[2] == "goal_reached"
if (result["status"] != sys.argv[2] or result["success"] != success
        or int(sys.argv[3]) != int(not success)):
    raise SystemExit(f"Unexpected outcome: {result}")
PY
    cmp "$reference/plan.json" "$out/$name"/*Z/plan.json
}
run_case stop headland stop obstacle_stop
run_case detour headland replan goal_reached
run_case blocked blocked replan no_path
run_case clear clear replan goal_reached
for f in trajectory.csv scans.jsonl gyro.csv odometry.csv; do
    cmp "$reference/$f" "$out"/clear/*Z/"$f"
done
python3 scripts/audit_pose_feedback.py "$out"/{stop,detour,blocked,clear}/*Z > "$out/audit.tmp"
mv "$out/audit.tmp" "$out/audit.json"
echo "Verified all four recordings in $out"
