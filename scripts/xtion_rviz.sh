#!/usr/bin/env bash
# ASUS Xtion Pro (Live) depth camera -> point cloud + images in RViz.
# Args pass through, e.g.: color:=false   rviz:=false   parent_frame:=world x:=0.6 z:=0.5
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
set -u

if ! lsusb -d 1d27: >/dev/null 2>&1; then
  echo "No Xtion/PrimeSense device (USB 1d27:*) found. Plug it in (USB 2.0 port preferred) and retry." >&2
  exit 1
fi

exec ros2 launch arm_o7_depth xtion.launch.py "$@"
