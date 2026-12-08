source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
source /opt/ros/humble/setup.bash
source "$PIPER_WS_DIR/install/setup.bash"
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11375 GAZEBO_MODEL_DATABASE_URI=
export PYTHONPATH="$PIPER_WS_DIR/pbvs_sim:${PYTHONPATH:-}"
