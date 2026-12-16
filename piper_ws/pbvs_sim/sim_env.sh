source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
source /opt/ros/humble/setup.bash
source "$PIPER_WS_DIR/install/setup.bash"
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11375 GAZEBO_MODEL_DATABASE_URI=
export PYTHONPATH="$PIPER_WS_DIR/pbvs_sim:$PIPER_WS_DIR/src/piper_pbvs_ctrl:${PYTHONPATH:-}"
if [[ "${PBVS_RENDERER:-}" == nvidia ]]; then
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
fi
if [[ "${PBVS_BACKEND:-}" == opencl ]]; then
    export OPENCV_OPENCL_DEVICE='NVIDIA:GPU:' OPENCV_DNN_OPENCL_ALLOW_ALL_DEVICES=1
fi
if [[ "${PBVS_BACKEND:-}" == cuda ]]; then
    _pbvs_gpu="$PIPER_WS_DIR/pbvs_sim/runtime/ort-gpu"
    export PYTHONPATH="$_pbvs_gpu:$PYTHONPATH"
    for _pbvs_lib in "$_pbvs_gpu"/nvidia/*/lib; do
        if [[ -d "$_pbvs_lib" ]]; then
            export LD_LIBRARY_PATH="$_pbvs_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        fi
    done
    unset _pbvs_gpu _pbvs_lib
fi
