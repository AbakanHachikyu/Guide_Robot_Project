#!/usr/bin/env bash
# User-space Python runtime only; system ROS/Gazebo are installed separately.
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
python3 -c 'import cv2,numpy; print("OpenCV",cv2.__version__)' || { echo 'Install Ubuntu package python3-opencv first'; exit 1; }
python3 -m venv --system-site-packages "$HOME/.venvs/guide-robot"
"$HOME/.venvs/guide-robot/bin/pip" install --disable-pip-version-check 'numpy<2' onnxruntime==1.20.1
(cd controller && echo 'fa2c856b0effedce4f49fffd121f438247a64c8f633bf0e6d5e5960e869ccc5a  models/yolov8n.onnx' | sha256sum --check)
echo 'Python environment and detector ready.'
