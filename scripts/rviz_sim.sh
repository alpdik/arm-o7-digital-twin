#!/usr/bin/env bash
# Gazebo-free twin in ONE terminal: mock hardware + MoveIt/RViz + arbiter.
# Replaces terminal1_gazebo.sh + terminal2_robot.sh when you only need RViz.
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
set -u

exec ros2 launch arm_o7_bringup rviz_sim.launch.py "$@"
