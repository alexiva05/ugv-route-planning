#!/usr/bin/env bash
# Start a new v1 GUI run using the original external asset bundle.
set -euo pipefail
cd "$(dirname "$0")/.."
dir=/workspace/research-data/assets/agro-field-v1-preview
exec bash scripts/show_navigation.sh --field "$dir/field.usda" \
    --scenario /workspace/ugv-route-planning/assets/agro-field-v1/scenario.json \
    --pose-source odometry --bias-deg-s 0.1 --live-sensors \
    --output-dir /workspace/research-data/runs/agro-field-v1-gui "$@"
