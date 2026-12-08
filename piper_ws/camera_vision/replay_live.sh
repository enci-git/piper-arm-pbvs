#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=81 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
bag="${1:-bags/static-20261126-170335}"
label="${2:-verified-live}"
rate="${3:-1}"
mkdir -p analysis
../pbvs_sim/.venv/bin/python -u vision.py --board 11 8 --square-mm 20  --require-depth --replay --seconds 85 --label "$label" >"analysis/$label.log" 2>&1 &
vision_pid=$!
cleanup() {
 kill -TERM "$vision_pid" 2>/dev/null || true
 if [ -n "${player_pid:-}" ]; then kill -INT "$player_pid" 2>/dev/null || true; fi
 wait "$vision_pid" 2>/dev/null || true
}
trap cleanup EXIT
sleep 3
ros2 bag play "$bag" --rate "$rate" --read-ahead-queue-size 20 >"analysis/$label.player.log" 2>&1 &
player_pid=$!
wait "$player_pid"
wait "$vision_pid"
