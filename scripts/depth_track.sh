#!/usr/bin/env bash
# Red bronchoscope distance (Xtion) -> arm joint 3, in the Gazebo-free sim/RViz.
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
set -u
exec ros2 launch arm_o7_depth depth_track.launch.py "$@"
