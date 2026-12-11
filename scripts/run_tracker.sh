#!/usr/bin/env bash
set -eo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "${project_root}/.venv312/bin/activate"
source "${project_root}/ros2_ws/install/setup.bash"
set -u
export TOF_PROJECT_ROOT="${project_root}"

# Safe default: the tracker runs and displays results, but the real servo is not opened.
exec ros2 launch tof_human_tracker tof_servo_tracking.launch.py \
  project_root:="${project_root}" \
  "$@"
