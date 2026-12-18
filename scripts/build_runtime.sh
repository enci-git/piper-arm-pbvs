#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
source /opt/ros/humble/setup.bash
cd "$PIPER_WS_DIR"
mkdir -p runtime
colcon --log-base runtime/log build --base-paths src --build-base runtime/build \
  --install-base runtime/install --packages-select piper_msgs piper_description piper_gazebo piper_pbvs_ctrl
# Export the audited detector and weights for use without importing Gazebo.
mkdir -p runtime/vision
for f in pbvs_sim/board_pose.py pbvs_sim/detector.py pbvs_sim/runs/target_pretrained/weights/best.onnx; do
    dst="runtime/vision/${f##*/}"
    if [[ ! -e "$dst" ]]; then cp -n "$f" "$dst"; fi
    cmp "$f" "$dst" || { echo "Vision export differs: $dst (inspect before replacing)" >&2; exit 1; }
done
