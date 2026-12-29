#!/usr/bin/env bash
# Run the Isaac Lab GUI tutorial with the File menu enabled.
set -euo pipefail

isaaclab_dir="${ISAACLAB_PATH:-/workspace/isaaclab}"

cd "$isaaclab_dir"
exec "$isaaclab_dir/isaaclab.sh" -p scripts/tutorials/00_sim/create_empty.py \
  --viz kit --kit_args="--enable omni.kit.menu.file"
