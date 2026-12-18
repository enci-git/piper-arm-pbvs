#!/usr/bin/env bash
# Read-only, no camera, ROS nodes, SocketCAN or SDK connection.
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
pkg=$(ros2 pkg prefix piper_pbvs_ctrl)
if [[ "$pkg" != "$PIPER_WS_DIR/runtime/install/piper_pbvs_ctrl" ]]; then
    echo "Unexpected overlay: $pkg" >&2
    exit 2
fi
ros2 pkg prefix realsense2_camera >/dev/null
src=piper_ws/src/piper_pbvs_ctrl
installed=$(python3 -c 'import pathlib, piper_pbvs_ctrl; print(pathlib.Path(piper_pbvs_ctrl.__file__).parent)')
[[ "$installed" == "$pkg"/* ]] || { echo "Unexpected Python package: $installed" >&2; exit 2; }
for file in "$src"/piper_pbvs_ctrl/{*,*/*}.py "$src"/config/*.yaml; do
    case "$file" in
        *.yaml) target="$pkg/share/piper_pbvs_ctrl/config/${file##*/}" ;;
        *) target="$installed/${file#"$src"/piper_pbvs_ctrl/}" ;;
    esac
    cmp "$file" "$target" || { echo "Rebuild with ./scripts/build_runtime.sh" >&2; exit 2; }
done
cmp handeye_ws/calibrations/piper_d435_eih.calib "$HOME/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib" ||
    { echo "Calibration copies differ. Verify files before proceeding." >&2; exit 2; }
./scripts/observe_vision.sh --help >/dev/null
piper_ws/pbvs_sim/.venv/bin/python -B tests/regression/vision_smoke.py >&2
exec ros2 run piper_pbvs_ctrl pbvs_runtime preflight "$@"
