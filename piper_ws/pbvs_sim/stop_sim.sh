#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -eo pipefail
cd "$(dirname "$0")"
test -s sim.pid || exit 0
pid=$(cat sim.pid)
command=$(ps -p "$pid" -o args=)
session=$(ps -p "$pid" -o sid= | tr -d ' ')
if [ "$session" != "$pid" ] || [[ "$command" != *"ros2 launch $PWD/vision_sim.launch.py"* ]]; then
    echo "No managed vision simulation found for PID $pid." >&2
    exit 1
fi
kill -TERM -- "-$session"
for i in $(seq 1 20); do
    if ! ps -s "$session" -o stat= | grep -q '^[^Z]'; then exit 0; fi
    sleep .5
done
echo "Closing remaining processes in the vision simulation session."
kill -KILL -- "-$session" 2>/dev/null || true
