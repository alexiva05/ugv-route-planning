#!/usr/bin/env bash
# Replay the latest audited v1 route groups in a dedicated Isaac Sim window.
set -euo pipefail
exec docker exec -w /workspace/isaaclab isaac-lab-base-vkr-3-0-0 \
    ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/replay_isaac.py \
    --viz kit --device cpu "$@"
