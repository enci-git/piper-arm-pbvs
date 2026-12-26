#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
case "$*" in
    "") export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 ;;
    --legacy-view) export ROS_DOMAIN_ID=0 ;;
    *) echo "Usage: $0 [--legacy-view]" >&2; exit 2 ;;
esac
exec ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true align_depth.enable:=true pointcloud.enable:=false rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=640x480x30
