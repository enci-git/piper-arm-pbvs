#!/usr/bin/env bash
# Interactive target and the existing vision-only Gazebo controller.
set -eo pipefail
cd "$(dirname "$0")"
export PBVS_RENDERER="${PBVS_RENDERER:-nvidia}" PBVS_BACKEND="${PBVS_BACKEND:-cuda}"
export PBVS_PANEL=1 PBVS_FINE_CLOCK=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/panel_transport.xml"
source sim_env.sh
mkdir -p results
exec 9>results/simulation.lock
flock -n 9 || { echo '已有面板或自动实验正在运行。' >&2; exit 1; }
prefix="results/panel_$(date +%Y%m%d_%H%M%S)_$$"
owned=0
cleanup() {
    trap - EXIT
    for pid in ${panel_pid:-} ${servo_pid:-}; do
        kill -INT "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
    if (( owned )); then ./stop_sim.sh || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if ! { test -s sim.pid && ps -p "$(cat sim.pid)" -o args= | grep -q '[r]os2 launch .*vision_sim.launch.py'; }; then
    ./start_sim.sh 9>&-
    owned=1
    for i in {1..180}; do
        if grep -q 'activated .*arm_controller' sim.log; then break; fi
        sleep .5
    done
    grep -q 'activated .*arm_controller' sim.log || { tail -20 sim.log; exit 1; }
    export PBVS_LEAD="${PBVS_LEAD:-.022}"
fi
echo "正在复位仿真，日志 $prefix"
gz world -p 0
python3 target_motion.py --reset --log "$prefix.reset.csv"
start=$(python3 -c 'import numpy as np; print(*np.load("scene.npz")["q_start"])')
read -ra angles <<< "$start"
python3 ../piper_control/piper_command.py joints "${angles[@]}" >"$prefix.start.log" 2>&1 || { cat "$prefix.start.log"; exit 1; }
.venv/bin/python -u pbvs.py --enable-motion --seconds inf --log "$prefix.servo.csv" >"$prefix.servo.log" 2>&1 &
servo_pid=$!
python3 -u target_panel.py &
panel_pid=$!
wait -n "$panel_pid" "$servo_pid" || { tail -15 "$prefix.servo.log"; exit 1; }
