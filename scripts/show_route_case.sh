#!/usr/bin/env bash
# Launch a new live Kit run using one of the tested turn configurations.
set -euo pipefail
cd "$(dirname "$0")/.."
runs="$HOME/robotics/research-data/runs/isaaclab-3.0.0"
name=${1:-east-turn}
case "$name" in
    east-clear|west-clear) fixture=clear ;;
    east-side|west-side|west-turn) fixture=$name ;;
    east-always) fixture=east-side ;;
    east-turn) fixture=headland ;;
    *) echo "Use east-clear, east-side, east-always, east-turn, west-clear, west-side or west-turn" >&2; exit 2 ;;
esac
mode=route
if [[ "$name" == east-always ]]; then mode=replan; fi
folder=$(python3 - "$runs" <<'PY'
import sys
from pathlib import Path
latest = max(Path(sys.argv[1]).glob("routes-v1-*/audit.json"), key=lambda p:p.stat().st_mtime, default=None)
if latest is None:
    raise SystemExit("Run python3 scripts/check_routes.py first")
print(latest.parent.name)
PY
)
exec bash scripts/show_navigation.sh \
    --field /workspace/research-data/assets/agro-field-v1-preview/field.usda \
    --scenario "/workspace/research-data/runs/$folder/${name%%-*}.json" \
    --pose-source odometry --bias-deg-s 0.1 --live-sensors --contacts \
    --fixture "$fixture" --obstacle-response "$mode" \
    --output-dir "/workspace/research-data/runs/routes-gui/$name"
