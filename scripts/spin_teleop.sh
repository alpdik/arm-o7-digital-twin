#!/usr/bin/env bash
# SensorTag on the bronchoscope -> arm joint 5, palm flat, in the Gazebo-free sim/RViz.
# Args pass through, e.g.: fake:=true  address:=54:6C:0E:xx:xx:xx  sim:=false
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
set -u
exec ros2 launch arm_o7_spin spin_teleop.launch.py "$@"
