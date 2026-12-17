#!/usr/bin/env bash
# One-time: convert the glove GRU/LSTM checkpoints (.pt) to numpy for live mode.
# Torch lives only in an isolated venv; the ROS node itself needs numpy only.
# Replay mode needs none of this (it reads test_predictions.npz).
# python3-venv/ensurepip is not required: pip is bootstrapped with get-pip.py.
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
training="${1:-$HOME/Desktop/glove_training}"
venv="${GLOVE_FORECAST_VENV:-$HOME/.venvs/glove_forecast}"
out="$HOME/.cache/arm_o7_forecast_viz"

if [[ ! -x "$venv/bin/python" ]]; then
  python3 -m venv --without-pip "$venv"
fi
if ! "$venv/bin/python" -m pip --version >/dev/null 2>&1; then
  tmp="$(mktemp -d)"
  curl -sSfL https://bootstrap.pypa.io/get-pip.py -o "$tmp/get-pip.py"
  "$venv/bin/python" -I "$tmp/get-pip.py" -q
  rm -rf "$tmp"
fi
"$venv/bin/python" -I -c "import torch, numpy" 2>/dev/null || {
  "$venv/bin/python" -m pip install -q --index-url https://download.pytorch.org/whl/cpu torch
  "$venv/bin/python" -m pip install -q numpy
}
"$venv/bin/python" -I "$project_dir/src/arm_o7_forecast_viz/tools/export_weights.py" \
  "$training/results" "$out" "$training/train_glove.py"
