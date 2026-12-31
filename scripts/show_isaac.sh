#!/usr/bin/env bash
# Shared case names for live physics, read-only replay and video export.
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
    --live) exec python3 scripts/check_routes.py "$@" ;;
    --mp4) shift; exec python3 scripts/export_isaac.py "$@" ;;
    --list) exec python3 scripts/export_isaac.py --list ;;
esac
exec docker exec -w /workspace/isaaclab isaac-lab-base-vkr-3-0-0 \
    ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/replay_isaac.py \
    --viz kit --device cpu "$@"
