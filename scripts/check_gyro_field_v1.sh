#!/usr/bin/env bash
# Repeat the odometry control run and change one gyro parameter at a time.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
reference=${1:-"$runs/field-v1-KWyDeZZS"}
container=isaac-lab-base-vkr-3-0-0
project=/workspace/ugv-route-planning
out=$(mktemp -d "$runs/gyro-v1-XXXXXXXX")
echo "Gyro calibration: $out"
cp scripts/{check_gyro_field_v1.sh,audit_pose_feedback.py} "$out/"
python3 scripts/check_gyro_calibration.py --output-dir "$out/signals"
docker inspect --format '{{.Image}}' "$container" > "$out/image.txt"
failed=0
for profile in baseline noise settle-offset drift; do
    echo "Starting $profile"
    code=0
    docker exec -w /workspace/isaaclab "$container" ./isaaclab.sh -p "$project/scripts/run_agro_field.py" \
        --field /workspace/research-data/assets/agro-field-v1-preview/field.usda \
        --scenario "$project/assets/agro-field-v1/scenario.json" \
        --viz none --device cpu --lidar --pose-source odometry --bias-deg-s 0.1 \
        --gyro-profile "$profile" --output-dir "/workspace/research-data/runs/${out##*/}/$profile" \
        > "$out/$profile.log" 2>&1 || code=$?
    echo "$code" > "$out/$profile.exit"
    if (( code )); then
        tail -40 "$out/$profile.log" >&2
        failed=1
    fi
    cmp "$reference"/odometry/*Z/plan.json "$out/$profile"/*Z/plan.json
done
for file in trajectory.csv scans.jsonl gyro.csv odometry.csv; do
    cmp "$reference"/odometry/*Z/"$file" "$out"/baseline/*Z/"$file"
done
cmp "$reference"/physx/*Z/plan.json "$reference"/odometry/*Z/plan.json
python3 scripts/audit_pose_feedback.py "$reference"/{physx,odometry}/*Z \
    "$out"/{baseline,noise,settle-offset,drift}/*Z | tee "$out/audit.json"
exit "$failed"
