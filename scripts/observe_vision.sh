#!/usr/bin/env bash
# Only the camera-vision front end. Does not start any driver.
set -eo pipefail
source "$(dirname "$0")/env.sh"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export PBVS_BACKEND="${PBVS_BACKEND:-cpu}"
export PIPER_VISION_ROOT="$PIPER_WS_DIR/runtime/vision"
test -f "$PIPER_VISION_ROOT/best.onnx"
cd "$PIPER_WS_DIR/camera_vision"
exec "${PIPER_VISION_PYTHON:-../pbvs_sim/.venv/bin/python}" -B vision.py --require-depth --seconds 0 "$@"
