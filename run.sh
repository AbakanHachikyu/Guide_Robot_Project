#!/usr/bin/env bash
# Launch only this project; never stop unrelated Gazebo/ROS processes.
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
ROOT="$PWD"
BACKEND="${1:-ros}"; shift || true
case "$BACKEND" in ros|native) ;; *) echo "Usage: bash run.sh [ros|native] [--no-display] [--headless] [--no-target]"; exit 2;; esac
HEADLESS=0; DISPLAY_DEBUG=1; WORLD=guide_world.sdf
for arg in "$@"; do case "$arg" in --headless) HEADLESS=1; DISPLAY_DEBUG=0;; --no-display) DISPLAY_DEBUG=0;; --no-target) WORLD=guide_world_no_target.sdf;; *) echo "Unknown option: $arg"; exit 2;; esac; done
export GZ_PARTITION="${GZ_PARTITION:-guide_robot_project}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_SIM_RESOURCE_PATH="$ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export QT_QPA_PLATFORM=xcb
# Use dedicated venv on notebook if installed, or local setup.py environment.
if [[ -x "$HOME/.venvs/guide-robot/bin/python" ]]; then PY="$HOME/.venvs/guide-robot/bin/python"
elif [[ -x "$ROOT/controller/.venv/bin/python" ]]; then PY="$ROOT/controller/.venv/bin/python"
else echo 'Missing Python environment. Run bash setup.sh first.'; exit 1; fi
if [[ "$BACKEND" == ros ]]; then
  [[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'Missing ROS 2 Jazzy. Run setup instructions in README.'; exit 1; }
fi
"$PY" -c 'import cv2, onnxruntime; print("OpenCV",cv2.__version__,"ONNX Runtime",onnxruntime.__version__)'
[[ -f "$ROOT/controller/models/yolov8n.onnx" ]] || { echo "Missing model"; exit 1; }
# Lock owned only by the launcher. Child processes must close descriptor 8.
exec 8>"/tmp/guide_robot_project_${ROS_DOMAIN_ID}.lock"
flock -n 8 || { echo "Project already running; stop the previous launch."; exit 1; }
mkdir -p logs
LOGDIR="$ROOT/logs/$(date +%Y%m%d_%H%M%S)"
mkdir "$LOGDIR"
echo "$LOGDIR" > logs/last_run.txt
PIDS=()
cleanup() {
  trap - EXIT INT TERM
  if [[ ${#PIDS[@]} -gt 0 ]]; then
    # Each child has its own new session/process group. Only these groups are ours.
    for ((i=${#PIDS[@]}-1;i>=0;i--)); do kill -INT -- "-${PIDS[i]}" 2>/dev/null || true; done
    sleep 2
    for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
    sleep 3
    for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
    wait || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
GZ_ARGS=(-r -v 3)
if (( HEADLESS )); then GZ_ARGS+=(-s --headless-rendering); fi
setsid gz sim "${GZ_ARGS[@]}" "$ROOT/$WORLD" > "$LOGDIR/gazebo.log" 2>&1 8>&- &
GZ_PID=$!;PIDS+=("$GZ_PID")
if [[ "$BACKEND" == ros ]]; then
 set +u; source /opt/ros/jazzy/setup.bash; set -u
 setsid /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge --ros-args -p "config_file:=$ROOT/bridge.yaml" > "$LOGDIR/bridge.log" 2>&1 8>&- &
 PIDS+=($!)
 ENTRY=ros_guide.py
else ENTRY=gz_guide.py; fi
ARGS=(--debug-file "$LOGDIR/camera.jpg")
if (( DISPLAY_DEBUG )); then ARGS+=(--display); fi
# Start immediately, controller waits safely for fresh sensors.
setsid "$PY" -u "$ROOT/controller/$ENTRY" "${ARGS[@]}" > "$LOGDIR/controller.log" 2>&1 8>&- &
CTRL_PID=$!; PIDS+=("$CTRL_PID")
echo "Gazebo + $BACKEND started. Logs: $LOGDIR"
echo "Ctrl+C stops only this project. The controller waits for image, scan, and odometry."
# Keep launcher alive only while both simulator and controller are running.
while kill -0 "$GZ_PID" 2>/dev/null && kill -0 "$CTRL_PID" 2>/dev/null; do sleep 1; done
if ! kill -0 "$CTRL_PID" 2>/dev/null; then echo 'Controller exited:'; tail -30 "$LOGDIR/controller.log"; fi
if ! kill -0 "$GZ_PID" 2>/dev/null; then echo 'Gazebo exited:'; tail -30 "$LOGDIR/gazebo.log"; fi
