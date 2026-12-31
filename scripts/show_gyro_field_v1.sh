#!/usr/bin/env bash
# New live Kit run, not a replay of recorded measurements.
set -euo pipefail
case "${1:-}" in
    baseline|noise|drift|settle-offset) profile=$1; shift ;;
    *) echo "Usage: bash scripts/show_gyro_field_v1.sh baseline|noise|drift|settle-offset" >&2; exit 2 ;;
esac
exec bash "$(dirname "$0")/show_agro_field_v1.sh" --gyro-profile "$profile" "$@"
