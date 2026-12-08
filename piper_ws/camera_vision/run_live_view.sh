#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 PBVS_BACKEND=openvino
mkdir -p runtime
log="runtime/live-vision-$(date +%Y%m%d-%H%M%S)-$$.log"
vision_pid=""
viewer_pid=""
cleanup() {
  trap - EXIT INT TERM
  for pid in "$vision_pid" "$viewer_pid"; do
    if [ -n "$pid" ]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
  for pid in "$vision_pid" "$viewer_pid"; do
    if [ -n "$pid" ]; then wait "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
./run_vision.sh --width-mm 114 --height-mm 80 --seconds 0 "$@" >"$log" 2>&1 &
vision_pid=$!
python3 -u view_rgb_depth_pose.py &
viewer_pid=$!
echo "Continuous vision and viewer started. Close the window or press Ctrl+C to stop."
echo "Vision log: $log"
wait -n "$vision_pid" "$viewer_pid"
