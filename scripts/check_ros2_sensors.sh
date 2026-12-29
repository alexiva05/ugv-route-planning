#!/usr/bin/env bash
# Full offline preflight, then a short DDS test on the end of the run.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
run=${1:-"$runs/gyro-ab-Bd4mSZTm/biased/20261229T181756_197103Z"}
run=$(realpath -e "$run")
python3 -B scripts/ros2_sensors.py "$run" --check
docker run --rm --network none \
    -e ROS_DOMAIN_ID=73 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e PYTHONDONTWRITEBYTECODE=1 -w /ugv -v "$PWD:/ugv:ro" -v "$run:/recording:ro" \
    ros:jazzy-ros-base bash -ec '
        export PYTHONPATH="/ugv/src:$PYTHONPATH"
        python3 -m unittest discover -s tests
        exec python3 -u scripts/verify_ros2_sensors.py /recording
    '
