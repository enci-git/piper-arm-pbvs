#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -e
cd "$(dirname "$0")"
echo "Keep the camera fixed and keep all board corners visible during motion."
echo "0-15s hold; 15-40s slow lateral motion; 40-60s gentle tilt;"
echo "60-65s fully cover the board; 65s uncover; then hold to the end."
echo "ROS state: LOST -> REACQUIRING -> TRACKING."
exec ./record_static.sh "${1:-90}" dynamic
