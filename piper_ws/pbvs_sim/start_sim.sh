#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
cd "$(dirname "$0")"
source sim_env.sh
if [ -s sim.pid ] && ps -p "$(cat sim.pid)" -o args= | grep -q '[r]os2 launch .*vision_sim.launch.py'; then
    echo "Vision simulation already running as PID $(cat sim.pid)"
    exit 0
fi
if ss -H -ltn 'sport = :11375' | grep -q .; then
    echo "Gazebo port 11375 is already in use. Check the previous vision simulation." >&2
    exit 1
fi
if [ -z "${DISPLAY:-}" ]; then
    read -r DISPLAY XAUTHORITY < <(ps -u "$(id -u)" -o args= |
        awk '($1 ~ /(^|\/)Xwayland$/) {for (i=3; i<NF; ++i) if ($i=="-auth") {print $2, $(i+1); exit}}')
    export DISPLAY XAUTHORITY
fi
if ! xdpyinfo >/dev/null 2>&1; then
    echo "Gazebo camera requires a valid X display. Run from Ubuntu desktop or export DISPLAY and XAUTHORITY." >&2
    exit 1
fi
if [ -f sim.log ]; then
    mv sim.log "sim.$(date +%Y%m%d-%H%M%S).log"
fi
nohup setsid ros2 launch "$PWD/vision_sim.launch.py" >sim.log 2>&1 </dev/null &
echo $! >sim.pid
echo "Vision simulation started as PID $(cat sim.pid)"
