#!/usr/bin/env bash
# Record actual collider paths while repeating the v1 odometry route.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
reference=${1:-"$runs/field-v1-KWyDeZZS/odometry/20261230T221417_042736Z"}
container=isaac-lab-base-vkr-3-0-0
project=/workspace/ugv-route-planning
out=$(mktemp -d "$runs/lidar-edges-XXXXXXXX")
echo "LiDAR: $out"
cp scripts/check_lidar_edges.sh "$out/"
docker inspect --format '{{.Image}}' "$container" > "$out/image.txt"
docker exec -w /workspace/isaaclab "$container" ./isaaclab.sh -p "$project/scripts/run_agro_field.py" \
    --field /workspace/research-data/assets/agro-field-v1-preview/field.usda \
    --scenario "$project/assets/agro-field-v1/scenario.json" \
    --viz none --device cpu --lidar-surfaces --pose-source odometry --bias-deg-s 0.1 \
    --output-dir "/workspace/research-data/runs/${out##*/}" > "$out/isaac.log" 2>&1 || {
    tail -40 "$out/isaac.log" >&2
    exit 1
}
for f in plan.json trajectory.csv scans.jsonl gyro.csv odometry.csv; do
    cmp "$reference/$f" "$out"/*Z/"$f"
done
python3 scripts/audit_lidar_edges.py "$out"/*Z "$out/audit"
