#!/usr/bin/env bash
set -eo pipefail
mode=all
if [ "$#" -gt 0 ]; then mode="$1"; fi
case "$mode" in real|sim|all) ;; *) echo "Use real, sim or all"; exit 2;; esac
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-rosdep python3-venv python3-pip python3-numpy python3-scipy python3-opencv python3-can ros-humble-cv-bridge ros-humble-message-filters ros-humble-tf2-ros ros-humble-tf2-tools ros-humble-robot-state-publisher ros-humble-xacro ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui ros-humble-rviz2 ros-humble-rqt-image-view
if [ "$mode" != sim ]; then
 sudo apt-get install -y ros-humble-realsense2-camera ros-humble-realsense2-description ros-humble-diagnostic-updater ros-humble-aruco-opencv
fi
if [ "$mode" != real ]; then
 sudo apt-get install -y python3-pyqt5 python3-yaml x11-utils iproute2 g++ pkg-config libfcl-dev libassimp-dev gazebo ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-ros2-controllers
fi
