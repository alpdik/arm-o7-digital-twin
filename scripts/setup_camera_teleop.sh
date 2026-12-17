#!/usr/bin/env bash
# One-time setup for arm_o7_camera: a MediaPipe virtualenv and the pose models.
#
# The venv is isolated (no system or ~/.local site-packages) because MediaPipe
# needs its own NumPy/OpenCV; rclpy still comes from ROS through PYTHONPATH.
# python3-venv/ensurepip is not required: pip is bootstrapped with get-pip.py.
set -euo pipefail

venv="${ARM_O7_MEDIAPIPE_VENV:-$HOME/.venvs/arm_o7_mediapipe}"
models="$HOME/.cache/arm_o7_camera"
export PYTHONNOUSERSITE=1

if [[ ! -x "$venv/bin/python" ]]; then
  python3 -m venv --without-pip "$venv"
fi
if ! "$venv/bin/python" -m pip --version >/dev/null 2>&1; then
  tmp="$(mktemp -d)"
  curl -sSfL https://bootstrap.pypa.io/get-pip.py -o "$tmp/get-pip.py"
  "$venv/bin/python" -I "$tmp/get-pip.py" -q
  rm -rf "$tmp"
fi
"$venv/bin/python" -m pip install -q mediapipe matplotlib pyyaml typing_extensions lark

# OpenCV's Qt window looks for fonts only inside the wheel, which ships none.
fonts="$("$venv/bin/python" -c 'import cv2, os; print(os.path.join(os.path.dirname(cv2.__file__), "qt", "fonts"))')"
mkdir -p "$fonts"
ln -sf /usr/share/fonts/truetype/dejavu/DejaVuSans*.ttf "$fonts/"

mkdir -p "$models"
[[ -s "$models/hand_landmarker.task" ]] || curl -sSfL -o "$models/hand_landmarker.task" \
  "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task"
for variant in lite full heavy; do
  file="$models/pose_landmarker_$variant.task"
  [[ -s "$file" ]] || curl -sSfL -o "$file" \
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_$variant/float16/latest/pose_landmarker_$variant.task"
done

source /opt/ros/jazzy/setup.bash
"$venv/bin/python" -c "import mediapipe, cv2, rclpy; print('mediapipe', mediapipe.__version__, 'opencv', cv2.__version__, 'OK')"
echo "venv: $venv"
echo "models: $models"
