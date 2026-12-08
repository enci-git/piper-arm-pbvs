#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
duration="${1:-60}"
if ! [[ "$duration" =~ ^[1-9][0-9]*$ ]]; then echo "Duration must be a positive integer"; exit 1; fi
mkdir -p bags
profile="${2:-static}"
if [[ "$profile" != static && "$profile" != dynamic ]]; then
 echo "Profile must be static or dynamic" >&2; exit 1
fi
prefix="bags/$profile-$(date +%Y%m%d-%H%M%S)"
ros2 bag record -o "$prefix"  /camera/camera/color/image_raw /camera/camera/color/camera_info  /camera/camera/aligned_depth_to_color/image_raw  /camera/camera/aligned_depth_to_color/camera_info >"$prefix.log" 2>&1 &
bag_pid=$!
cleanup() {
 kill -INT "$bag_pid" 2>/dev/null || true
 wait "$bag_pid" 2>/dev/null || true
}
trap cleanup EXIT
if [ "$profile" = dynamic ]; then
 ./run_chessboard.sh --seconds "$duration"
else
 ./run_chessboard.sh --require-depth --seconds "$duration"
fi
