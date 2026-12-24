#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p models
model=models/yolov8n.onnx
expected=fa2c856b0effedce4f49fffd121f438247a64c8f633bf0e6d5e5960e869ccc5a
if ! echo "$expected  $model" | sha256sum --check --status; then
  curl -fL --retry 2 -o "$model.download" 'https://huggingface.co/unileon-robotics/YOLO8-ONNX/resolve/1aea695/yolov8n.onnx'
  echo "$expected  $model.download" | sha256sum --check
  mv "$model.download" "$model"
fi
# Use Ubuntu system Python: ROS 2 Jazzy and Gazebo's bindings target this ABI.
${PYTHON:-/usr/bin/python3} -m venv --system-site-packages .venv
.venv/bin/python -m pip install 'numpy<2' 'onnxruntime==1.20.1'
if ! .venv/bin/python -c 'import cv2' 2>/dev/null; then
  .venv/bin/python -m pip install 'opencv-python-headless<4.12'
fi
echo 'Model verified; run .venv/bin/python gz_guide.py (or source ROS and use ros_guide.py).'
