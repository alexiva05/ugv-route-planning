#!/usr/bin/env bash
# Two independent headless runs. Keep the second case even if the first times out.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
container=isaac-lab-base-vkr-3-0-0
image=$(docker inspect --format '{{.Image}}' "$container")
out=$(mktemp -d "$runs/pose-ab-XXXXXXXX")
echo "Pose comparison: $out"
echo "$image" > "$out/image.txt"
cp scripts/check_pose_feedback.sh "$out/"
failed=0
for source in physx odometry; do
    echo "Starting $source"
    code=0
    docker exec -w /workspace/isaaclab "$container" \
        ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
        --viz none --device cpu --lidar --gyro --bias-deg-s 0.1 --pose-source "$source" \
        --output-dir "/workspace/research-data/runs/$(basename "$out")/$source" \
        > "$out/$source.log" 2>&1 || code=$?
    echo "$code" > "$out/$source.exit"
    if (( code )); then
        tail -40 "$out/$source.log" >&2
        failed=1
    fi
    if [[ -d "$out/$source" ]]; then
        cat "$out/$source"/*/result.json
    fi
done
cmp "$out/physx"/*/plan.json "$out/odometry"/*/plan.json
exit "$failed"
