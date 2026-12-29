#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export F1TENTH_OPPONENT=1
export F1TENTH_OPPONENT_BRAKE_S=18.0
source "${ROOT}/env.sh"
exec ros2 launch my_racing_controller nurburgring.launch.py use_safety:=true
