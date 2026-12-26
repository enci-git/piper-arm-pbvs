#!/usr/bin/env bash
# Every invocation owns its own launch process and output tree.
set -eo pipefail
source "$(dirname "$0")/env.sh"
root=$PIPER_PROJECT_ROOT
s=$PIPER_WS_DIR/pbvs_sim
case "${1:-}" in auto|constant|accept|panel|probe|range|scan) mode=$1;; *) echo 'usage: scripts/simulation.sh auto|constant|accept|panel|probe|range|scan'; exit 2;; esac
test -f "$PIPER_WS_DIR/runtime/install/setup.bash"
if [[ $mode == scan ]]; then
    source /opt/ros/humble/setup.bash
    source "$PIPER_WS_DIR/runtime/install/setup.bash"
    export PYTHONPATH="$s:${PYTHONPATH:-}" PBVS_START=alignment OPENBLAS_NUM_THREADS=1
    exec python3 "$root/tests/regression/scan_workspace.py"
fi
test -x "$s/.venv/bin/python"
test -f "$s/runs/target_pretrained/weights/best.onnx"
mkdir -p "$PIPER_WS_DIR/runtime"
exec 8>"$PIPER_WS_DIR/runtime/launch.lock"
flock -n 8 || { echo 'Simulation already active'; exit 1; }
if pgrep -x gzserver || ss -H -ltn 'sport = :11375' | grep -q .; then exit 1; fi
out=$(mktemp -d "$PIPER_WS_DIR/runtime/$mode.XXXXXXXX")
echo "RUN=$out"
mkdir -p "$out/scripts" "$out/piper_ws/pbvs_sim/results"
cp "$root/scripts/env.sh" "$out/scripts/"
ln -s "$PIPER_WS_DIR/runtime/install" "$out/piper_ws/install"
ln -s "$PIPER_WS_DIR/piper_control" "$out/piper_ws/piper_control"
cd "$out/piper_ws/pbvs_sim"
cp "$s"/{scene.py,sim_mount.calib,board_pose.py,detector.py,vision_sim.launch.py,sim_env.sh,target_motion.py,target_panel.py,evaluate.py,run_trial.sh,panel_transport.xml,fine_clock.yaml} .
cp "$s/pbvs.py" optimized.py
cp "$root/scripts/gazebo_servo.py" pbvs.py
for d in assets runs runtime .venv; do ln -s "$s/$d" "$d"; done
export ROS_LOG_DIR="$out/roslog" PBVS_RENDERER="${PBVS_RENDERER:-nvidia}" PBVS_BACKEND="${PBVS_BACKEND:-cuda}"
export PBVS_LEAD="${PBVS_LEAD:-.022}" PBVS_FINE_CLOCK=1 PBVS_START=alignment PBVS_WIDTH=640
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 YOLO_AUTOINSTALL=false
unset PBVS_PANEL PBVS_CONSTANT PBVS_ACCEPT FASTRTPS_DEFAULT_PROFILES_FILE
if [[ "${PBVS_TRANSPORT:-shm}" == shm ]]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/panel_transport.xml"; fi
if [[ $mode == panel || $mode == probe || $mode == range ]]; then
    export PBVS_PANEL=1 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/panel_transport.xml"
fi
source sim_env.sh
xdpyinfo >/dev/null
python3 - "$mode" <<'PY'
import rclpy, time
rclpy.init(args=[])
n=rclpy.create_node('simulation_isolation_check')
time.sleep(2)
names=n.get_node_names()
n.destroy_node()
rclpy.shutdown()
if names != ['simulation_isolation_check']:
    raise RuntimeError(f'Domain 74 occupied: {names}')
PY
# A noninteractive shell can leave background children ignoring SIGINT.
setsid env --default-signal=INT ros2 launch "$PWD/vision_sim.launch.py" >sim.log 2>&1 &
pid=$!
servo=
alive() { ps -s "$pid" -o stat= | grep '^[^Z]' >/dev/null; }
cleanup() {
    trap - EXIT INT TERM
    set +e
    if [[ -n "$servo" ]]; then kill -INT "$servo" 2>/dev/null; wait "$servo"; fi
    if kill -0 "$pid" 2>/dev/null; then kill -INT "$pid"; fi
    for i in {1..150}; do alive || break; sleep .1; done
    if alive; then
        echo 'Shutdown timeout; inspect session' "$pid" >&2
        exit 3
    fi
    wait "$pid"
    if ss -H -ltn 'sport = :11375' | grep -q .; then echo 'Port still occupied'; exit 4; fi
    echo "STOP_OK sid=$pid"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for i in {1..160}; do
    if grep -q 'activated .*arm_controller' sim.log; then break; fi
    kill -0 "$pid" || break
    sleep .5
done
grep -q 'activated .*arm_controller' sim.log || { tail -30 sim.log; exit 1; }
if [[ $mode == accept ]]; then
    export PBVS_ACCEPT=1
    ./run_trial.sh .1 accept
    python3 "$root/tests/regression/accept.py" results/accept | tee results/metrics.txt
    exit
fi
if [[ $mode == auto || $mode == constant ]]; then
    if [[ $mode == constant ]]; then export PBVS_CONSTANT=1; fi
    ./run_trial.sh .1 auto
    python3 "$root/tests/regression/stats.py" auto results/auto | tee results/metrics.txt
    exit
fi
gz world -p 0
python3 target_motion.py --reset --log results/panel.reset.csv
start=$(python3 -c 'import numpy as np; print(*np.load("scene.npz")["q_start"])')
read -ra angles <<< "$start"
python3 ../piper_control/piper_command.py joints "${angles[@]}" >results/panel.start.log 2>&1
.venv/bin/python -u pbvs.py --enable-motion --seconds inf --log results/panel.servo.csv >results/panel.servo.log 2>&1 &
servo=$!
if [[ $mode == probe || $mode == range ]]; then
    QT_QPA_PLATFORM=offscreen python3 -u "$root/tests/regression/panel_probe.py" "$mode" |tee results/probe.txt
    grep -q COMPLETE results/probe.txt
    if [[ $mode == range ]]; then
        python3 "$root/tests/regression/range_stats.py" | tee results/metrics.txt
    else
        python3 "$root/tests/regression/stats.py" panel results/qt.csv |tee results/metrics.txt
    fi
else
    python3 -u target_panel.py
fi
kill -0 "$servo"
