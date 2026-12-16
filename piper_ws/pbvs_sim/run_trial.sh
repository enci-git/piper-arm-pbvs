#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
cd "$(dirname "$0")"
source sim_env.sh
speed="${1:-0.035}"
label="${2:-trial}"
weights="${3:-runs/target_pretrained/weights/best.onnx}"
mode="${4:---enable-motion}"
mkdir -p results
exec 9>results/simulation.lock
flock -n 9 || { echo "已有面板或自动实验正在运行。" >&2; exit 1; }
prefix="results/$label"
if [ -f "$prefix.servo.csv" ]; then
    echo "Trial output already exists. Choose another label." >&2
    exit 1
fi
test -f "$weights"
gz world -p 0
python3 target_motion.py --reset --log "$prefix.reset.csv"
start=$(python3 -c 'import numpy as np; print(*np.load("scene.npz")["q_start"])')
read -ra angles <<< "$start"
python3 ../piper_control/piper_command.py joints "${angles[@]}" >"$prefix.start.log" 2>&1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 YOLO_AUTOINSTALL=false
.venv/bin/python -u pbvs.py --weights "$weights" --seconds 240 --log "$prefix.servo.csv" --preview "$prefix.preview.png" "$mode"     >"$prefix.servo.log" 2>&1 &
servo_pid=$!
cleanup() {
    if kill -0 "$servo_pid" 2>/dev/null; then
        kill -INT "$servo_pid"
        for i in $(seq 1 40); do
            kill -0 "$servo_pid" 2>/dev/null || break
            sleep .25
        done
        if kill -0 "$servo_pid" 2>/dev/null; then
            kill -TERM "$servo_pid"
            sleep 1
            kill -KILL "$servo_pid" 2>/dev/null || true
        fi
        wait "$servo_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
ready=0
for i in $(seq 1 240); do
    if [ -s "$prefix.servo.csv" ] && awk -F, '$3=="1"{found=1} END{exit !found}' "$prefix.servo.csv"; then
        ready=1
        break
    fi
    kill -0 "$servo_pid"
    sleep .25
done
if [ "$ready" -ne 1 ]; then
    echo "No usable YOLO+PnP observations. See $prefix.servo.log and $prefix.servo.csv." >&2
    exit 1
fi
python3 -u target_motion.py --speed "$speed" --log "$prefix.truth.csv" | tee "$prefix.scenario.log"
kill -0 "$servo_pid" || { echo "Servo exited during scenario. See $prefix.servo.log" >&2; exit 1; }
cleanup
python3 evaluate.py "$prefix.servo.csv" "$prefix.truth.csv" | tee "$prefix.summary.txt"
