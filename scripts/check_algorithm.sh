#!/usr/bin/env bash
# Offline algorithm checks with synthetic ROS inputs.
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
piper_ws/pbvs_sim/.venv/bin/python -B tests/regression/vision_smoke.py
(
    cd piper_ws/src/piper_pbvs_ctrl
    python3 -m pytest -q test/test_alignment.py
)
python3 -B tests/regression/shadow_ros.py
echo '离线视觉、对准和合成 ROS 跟随测试通过。'
