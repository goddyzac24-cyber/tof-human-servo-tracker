#!/usr/bin/env bash
set -eo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "${project_root}/.venv312/bin/activate"
set -u

# Ubuntu installs colcon and ROS code generators outside the virtual environment.
export PYTHONPATH="/usr/lib/python3/dist-packages:/opt/ros/jazzy/lib/python3.12/site-packages${PYTHONPATH:+:${PYTHONPATH}}"

cd "${project_root}/ros2_ws"
python -m colcon build --symlink-install

echo "Build complete. Start safely with: scripts/run_tracker.sh"
