#!/usr/bin/env bash
# Start the existing interactive hardware controller after offline checks.
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
check_only=false
options=()
initialize=()
for arg in "$@"; do
    case "$arg" in
        --initialize) initialize=(--initialize) ;;
        --check) check_only=true ;;
        --switch-mode) options=(--switch-mode) ;;
        *) echo "用法: $0 [--check] [--switch-mode] [--initialize]" >&2; exit 2 ;;
    esac
done
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1
site=/etc/piper-pbvs/site.yaml
python3 - "$site" "${options[@]}" <<'PYTHON'
import sys
import yaml

with open(sys.argv[1]) as stream:
    site = yaml.safe_load(stream)
cfg = site['settings']
target = f"ArUco {cfg['aruco_id']}" if 'aruco_id' in cfg else '四色板'
print('视觉目标', target, cfg.get('board_mm'), 'mm')
print('正式启动将自动判断并按需切换至 CAN MOVE J' if site.get('allow_mode_switch') is True else '现场未批准模式切换')
for key in ('motor_replies', 'kinematic_model'):
    if key not in cfg:
        print(f'缺少 settings.{key}')
if '--switch-mode' in sys.argv and site.get('allow_mode_switch') is not True:
    raise SystemExit('无法请求切换，未启动控制。')
PYTHON
if ! report=$(./scripts/check_runtime.sh --site-draft "$site" "${initialize[@]}" 2>&1); then
    echo '预检失败，未启动控制。' >&2
    grep -E '"([a-z_]+_error)":|"stop_latched": true' <<< "$report" >&2 ||
        echo "$report" >&2
    exit 1
fi
if (( ${#initialize[@]} )); then
    echo '已检查初始化目标 [0, 1, -0.95, 0, 0.65, 0] rad。实际路径须启动时根据反馈检查。'
fi
echo "离线预检通过。"
if "$check_only"; then
    exit 0
fi
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
echo '请确认视觉节点已就绪，现场确认后机械臂可能立即运动。'
exec ros2 run piper_pbvs_ctrl pbvs_runtime control "${options[@]}" "${initialize[@]}"
