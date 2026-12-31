#!/usr/bin/env bash
# Live Kit run on a copy of the scene. Deliberate stops return exit code 1.
set -euo pipefail
case "${1:-detour}" in
    detour) fixture=headland; mode=replan ;;
    stop) fixture=headland; mode=stop ;;
    blocked|clear) fixture=$1; mode=replan ;;
    *) echo "Usage: bash scripts/show_obstacles.sh [detour|stop|blocked|clear]" >&2; exit 2 ;;
esac
exec bash "$(dirname "$0")/show_agro_field_v1.sh" --fixture "$fixture" --obstacle-response "$mode"
