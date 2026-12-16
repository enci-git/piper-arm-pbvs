#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 PBVS_BACKEND=openvino
exec ../pbvs_sim/.venv/bin/python vision.py "$@"
