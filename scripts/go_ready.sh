#!/usr/bin/env bash
# Smoothly move the PiPER arm to the centered READY_POSE [0, 1.0, -0.95, 0, 0.65, 0] rad.
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash

can_port="${1:-can0}"
speed_pct="${2:-35}"
exec python3 - "$can_port" "$speed_pct" <<'PY'
import sys, time
import numpy as np
from piper_sdk import C_PiperInterface_V2
from piper_pbvs_ctrl.hardware_backend.driver import exclusive
from piper_pbvs_ctrl.hardware_backend.owner import LOCK
from piper_pbvs_ctrl.live_bridge import READY_POSE, read_joints_rad, startup_piper

can_port = sys.argv[1]
speed_pct = int(sys.argv[2])

with exclusive(LOCK):
    piper = C_PiperInterface_V2(can_port)
    try:
        piper.ConnectPort()
        time.sleep(0.3)
        q0 = read_joints_rad(piper)
        max_deg = float(np.degrees(np.max(np.abs(READY_POSE - q0))))
        dur = max(3.0, max_deg / 30.0)
        startup_piper(piper, speed_pct=speed_pct, do_lift=True, lift_duration_s=dur)
    finally:
        piper.DisconnectPort()
PY
