#!/usr/bin/env bash
# One new run, one read-only ROS sidecar. Never attach ROS to the host network.
set -euo pipefail
cd "$(dirname "$0")/.."
viz=(--viz none)
case ${1:-} in
    --gui) viz=(--viz kit --render --draw-navigation) ;;
    "") ;;
    *) echo "Usage: bash scripts/check_ros2_live.sh [--gui]" >&2; exit 2 ;;
esac
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
ref="$runs/gyro-ab-Bd4mSZTm/biased/20261229T181756_197103Z"
isaac=isaac-lab-base-vkr-3-0-0
python3 -B scripts/ros2_sensors.py "$ref" --check
docker exec "$isaac" test -r /workspace/ugv-route-planning/scripts/run_agro_field.py
out=$(mktemp -d "$runs/ros-live-XXXXXXXX")
echo "Live run: $out"
cleanup() {
    if [[ -s "$out/ros.cid" ]]; then
        docker stop -t 2 "$(cat "$out/ros.cid")" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT
docker run --rm --cidfile "$out/ros.cid" --network none \
    -e ROS_DOMAIN_ID=73 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e PYTHONDONTWRITEBYTECODE=1 -w /ugv -v "$PWD:/ugv:ro" \
    -v "$ref:/reference:ro" -v "$out:/live:ro" \
    ros:jazzy-ros-base bash -ec '
        export PYTHONPATH="/ugv/src:$PYTHONPATH"
        python3 -m unittest discover -s tests
        exec python3 -u scripts/verify_ros2_sensors.py /reference --live /live
    ' > >(tee "$out/ros.log") 2>&1 &
reader=$!
for ((i=0; i<600; ++i)); do
    if grep -q '^Waiting for new Isaac run' "$out/ros.log" 2>/dev/null; then break; fi
    if ! kill -0 "$reader" 2>/dev/null; then wait "$reader"; exit 1; fi
    sleep 0.1
done
grep -q '^Waiting for new Isaac run' "$out/ros.log" || { echo "ROS startup timeout" >&2; exit 1; }
docker exec -w /workspace/isaaclab "$isaac" \
    ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
    "${viz[@]}" --device cpu --lidar --gyro --live-sensors --bias-deg-s 0.1 \
    --output-dir "/workspace/research-data/runs/$(basename "$out")"
wait "$reader"
trap - EXIT
for file in plan.json trajectory.csv scans.jsonl gyro.csv; do
    cmp "$ref/$file" "$out"/*/"$file"
done
echo "LIVE A/B PASS: plan, trajectory, scans and gyro match reference."
