#!/usr/bin/env bash
# Host launcher for the existing Isaac Lab 3.0.0 container.
set -euo pipefail
exec docker exec -it -w /workspace/isaaclab isaac-lab-base-vkr-3-0-0 \
    ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
    --viz kit --device cpu --render --lidar --draw-navigation "$@"
