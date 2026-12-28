# Source this file before building or running the project.
# Usage: source robotics/f1tenth-autonomy/env.sh
#
# ROS 2 Jazzy uses the system Python 3.12. On this machine `python3` otherwise
# resolves to a Conda Python 3.14, which cannot import rclpy or the ROS packages.

_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# setup.bash is not nounset-safe. Preserve the caller's shell option.
_ROS_NOUNSET=0
case $- in
    *u*) _ROS_NOUNSET=1; set +u ;;
esac

# Prefer the ROS 2 installation and the system Python over Conda.
export PATH="/opt/ros/jazzy/bin:/usr/bin:/bin:${PATH}"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

# Keep this project's runs isolated from unrelated ROS graphs.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# Keep ROS logs and runtime state inside the project workspace.
export ROS_HOME="${_PROJECT_ROOT}/.ros"
export ROS_LOG_DIR="${ROS_HOME}/log"
mkdir -p "${ROS_LOG_DIR}"

if [ -f "${_PROJECT_ROOT}/sim_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${_PROJECT_ROOT}/sim_ws/install/setup.bash"
fi

# Use the simulator source from this copy. The distribution metadata may still
# point at the original ~/sim_ws clone, but this path takes precedence.
export PYTHONPATH="${_PROJECT_ROOT}/sim_ws/src/f1tenth_gym/gym:${PYTHONPATH:-}"

if [ "${_ROS_NOUNSET}" = "1" ]; then
    set -u
fi

unset _PROJECT_ROOT _ROS_NOUNSET
