#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${ROOT}/env.sh"
exec ros2 launch my_racing_controller nurburgring.launch.py use_safety:=true use_map_filter:=false
