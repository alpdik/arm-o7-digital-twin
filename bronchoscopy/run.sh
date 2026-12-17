#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo "Ubuntu 24.04 + ROS 2 Jazzy required. Install Jazzy Desktop first." >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${O7_SCOPE_DOMAIN:-47}"
export GZ_PARTITION="scope_${USER}_${ROS_DOMAIN_ID:-0}_$$"
mode="${1:-demo}"
case "$mode" in
  ports) python3 -m serial.tools.list_ports -v; exit ;;
  deps) sudo apt update && sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-ros2-control ros-jazzy-xacro ros-jazzy-moveit ros-jazzy-rviz2 python3-serial python3-yaml; exit ;;
  check|demo|COM[0-9]*|/dev/*) ;;
  *) echo 'bash run.sh [demo|COM5|/dev/ttyACM0|check|ports|deps] [--rviz]'; exit 2 ;;
esac
if [[ $# -gt 2 || ( $# -eq 2 && "$2" != --rviz ) ]]; then echo 'Expected --rviz'; exit 2; fi
if [[ "$PWD" == *" "* ]]; then echo 'Extract to a path without spaces.'; exit 2; fi
export O7_INPUT="$mode" O7_RVIZ=false
pkgs=(ros_gz_sim ros_gz_bridge gz_ros2_control controller_manager robot_state_publisher joint_state_broadcaster joint_trajectory_controller xacro)
if [[ "$2" == --rviz ]]; then
  export O7_RVIZ=true
  pkgs+=(moveit_ros_move_group moveit_configs_utils moveit_ros_visualization moveit_planners_ompl moveit_kinematics rviz2)
fi
missing=0
for pkg in "${pkgs[@]}"; do
  ros2 pkg prefix "$pkg" >/dev/null || missing=1
done
command -v gz >/dev/null || { echo 'gz missing'; missing=1; }
if [[ "$mode" == /dev/* ]]; then
  python3 -c 'import serial' || missing=1
  if [[ ! -c "$mode" || ! -r "$mode" || ! -w "$mode" ]]; then echo "Check USB device and permissions: $mode"; exit 1; fi
fi
if (( missing )); then echo 'Install dependencies with bash run.sh deps'; exit 1; fi
runtime="$(mktemp -d /tmp/o7_scope.XXXXXXXX)"
trap 'rm -rf -- "$runtime"' EXIT
python3 scene.py "$runtime"
export AMENT_PREFIX_PATH="$runtime:$AMENT_PREFIX_PATH"
export GZ_SIM_RESOURCE_PATH="$runtime/share:${GZ_SIM_RESOURCE_PATH:-}"
desc="$runtime/share/arm_o7_description"
[[ "$(ros2 pkg prefix arm_o7_description)" == "$runtime" ]] || { echo "Wrong model path"; exit 1; }
python3 joystick/check.py
xacro "$desc/urdf/arm_o7.urdf.xacro" hardware_type:=sim controllers_file:="$desc/config/sim_controllers.yaml" >/dev/null
if [[ "$mode" == check ]]; then
  gz sdf -k "$runtime/share/arm_o7_bringup/worlds/arm_lab.sdf"
  exit
fi
ros2 launch "$PWD/scope.launch.py"
