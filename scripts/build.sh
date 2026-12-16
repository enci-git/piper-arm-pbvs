#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$BASH_SOURCE")/env.sh"
mode=all
if [ "$#" -gt 0 ]; then mode="$1"; fi
case "$mode" in real) packages="piper_description piper_msgs piper_pbvs_ctrl piper";;
 sim|all) packages="piper_description piper_msgs piper_pbvs_ctrl piper piper_gazebo";;
 *) echo "Use real, sim or all"; exit 2;; esac
source /opt/ros/humble/setup.bash
cd "$PIPER_WS_DIR"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select $packages
if [ "$mode" != sim ]; then
 source "$PIPER_WS_DIR/install/setup.bash"
 cd "$HANDEYE_WS_DIR"
 rosdep install --from-paths src --ignore-src -r -y
 colcon build --symlink-install
fi
