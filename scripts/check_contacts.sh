#!/usr/bin/env bash
# Positive control first. The route with contacts must reproduce the existing detour.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
reference=${1:-"$runs/obstacles-v1-llCITzAC/detour/20261231T081737_166859Z"}
container=isaac-lab-base-vkr-3-0-0
project=/workspace/ugv-route-planning
out=$(mktemp -d "$runs/contacts-v1-XXXXXXXX")
echo "Contact verification: $out"
cp scripts/{check_contacts.sh,audit_pose_feedback.py,audit_contacts.py} "$out/"
docker inspect --format '{{.Image}}' "$container" > "$out/image.txt"
run_case() {
    local name=$1
    shift
    docker exec -w /workspace/isaaclab "$container" ./isaaclab.sh -p "$project/scripts/run_agro_field.py" \
        --field /workspace/research-data/assets/agro-field-v1-preview/field.usda \
        --scenario "$project/assets/agro-field-v1/scenario.json" \
        --viz none --device cpu --contacts --output-dir "/workspace/research-data/runs/${out##*/}/$name" \
        "$@" > "$out/$name.log" 2>&1 || {
        tail -65 "$out/$name.log" >&2
        exit 1
    }
    python3 - "$out/$name"/*Z/result.json "$name" <<'PY'
import json,sys
from pathlib import Path
result = json.loads(Path(sys.argv[1]).read_text())
print(result["status"], result["contacts"])
probe = sys.argv[2] == "probe"
if (not result["contact_events_measured"] or result["status"] != ("probe_verified" if probe else "goal_reached")
        or bool(result["contacts"]["field_steps"]) != probe):
    raise SystemExit("Unexpected contact result")
PY
}
run_case probe --contact-probe
run_case detour --pose-source odometry --bias-deg-s 0.1 --fixture headland --obstacle-response replan
for f in plan.json trajectory.csv scans.jsonl gyro.csv odometry.csv; do
    cmp "$reference/$f" "$out"/detour/*Z/"$f"
done
python3 scripts/audit_pose_feedback.py "$out"/detour/*Z > "$out/audit.tmp"
python3 scripts/audit_contacts.py "$out" > "$out/contact_summary.json"
mv "$out/audit.tmp" "$out/audit.json"
echo "Verified contact probe and repeat detour in $out"
