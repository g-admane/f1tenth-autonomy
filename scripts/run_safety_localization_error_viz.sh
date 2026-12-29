#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -z "${DISPLAY:-}" ]; then
    echo "DISPLAY is not set. Run this from a desktop terminal, or set DISPLAY before running." >&2
    exit 1
fi
export F1TENTH_LOCALIZATION_ERROR=1
export F1TENTH_LOC_OFFSET_X="${F1TENTH_LOC_OFFSET_X:-0.0}"
export F1TENTH_LOC_OFFSET_Y="${F1TENTH_LOC_OFFSET_Y:-0.2}"
export F1TENTH_LOC_OFFSET_YAW="${F1TENTH_LOC_OFFSET_YAW:-0.05}"
source "${ROOT}/env.sh"
exec ros2 launch my_racing_controller nurburgring.launch.py use_safety:=true use_rviz:=true
