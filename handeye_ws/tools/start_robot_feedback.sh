#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$PIPER_WS_DIR/install/setup.bash"
export ROS_DOMAIN_ID=0
root="$HANDEYE_WS_DIR"
model="$(ros2 pkg prefix piper_description)/share/piper_description/urdf/piper_description_old.urdf"
mkdir -p "$root/runtime"
exec 9>"$root/runtime/robot-feedback.lock"
flock -n 9 || { echo "Feedback launcher already running"; exit 0; }
reader=""
tfpid=""
cleanup() {
 trap - EXIT INT TERM
 for pid in "$reader" "$tfpid"; do
  if [ -n "$pid" ]; then kill -TERM "$pid" 2>/dev/null || true; fi
 done
 for pid in "$reader" "$tfpid"; do
  if [ -n "$pid" ]; then wait "$pid" 2>/dev/null || true; fi
 done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
python3 -u "$root/tools/piper_feedback_node.py" >"$root/runtime/piper-feedback.log" 2>&1 &
reader=$!
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" "$model" --ros-args -r __node:=piper_handeye_state_publisher -r joint_states:=/handeye/joint_states >"$root/runtime/piper-tf.log" 2>&1 &
tfpid=$!
echo "Official-SDK read-only feedback and old-model TF started. Base: base_link, effector: link6"
wait -n "$reader" "$tfpid"
