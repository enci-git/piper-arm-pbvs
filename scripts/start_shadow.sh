#!/usr/bin/env bash
# Live inputs, observation-only CAN and a file-backed planner.
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
exec python3 - "$@" <<'PY'
import argparse
import re
from pathlib import Path
import time
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, Shutdown
from piper_pbvs_ctrl.runtime import read_settings, shadow_camera

parser = argparse.ArgumentParser(prog='scripts/start_shadow.sh')
parser.add_argument('--profile', choices=['aruco', 'color'], default='aruco')
parser.add_argument('--channel', default='can0')
parser.add_argument('--check', action='store_true', help='offline configuration check only')
args = parser.parse_args()
if not re.fullmatch(r'can[0-9]+', args.channel):
    parser.error('请指定 can0 等物理 CAN 接口')
root = Path.cwd()
workspace = root / 'piper_ws'
filename = 'shadow_aruco.yaml' if args.profile == 'aruco' else 'shadow.yaml'
config = workspace / 'src/piper_pbvs_ctrl/config' / filename
calibration = root / 'handeye_ws/calibrations/piper_d435_eih.calib'
shadow_camera(calibration)
cfg = read_settings(config)
width, height = cfg.get('board_mm', (114., 80.))
vision = ['./scripts/observe_vision.sh', '--width-mm', str(width), '--height-mm', str(height)]
if 'aruco_id' in cfg:
    vision.extend(['--aruco-id', str(cfg['aruco_id'])])
output = workspace / 'runtime' / f'shadow-{time.time_ns()}.jsonl'
runtime = ['ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_runtime']
commands = [
    runtime + ['receive', '--channel', args.channel],
    ['./piper_ws/camera_vision/start_camera.sh'],
    vision,
    runtime + ['shadow', '--config', str(config), '--calibration', str(calibration),
               '--output', str(output)],
]
print('只读影子测试', args.channel, args.profile, cfg.get('aruco_id', ''), width, height, 'mm', flush=True)
service = LaunchService(argv=[])
service.include_launch_description(LaunchDescription([
    ExecuteProcess(cmd=cmd, output='screen', on_exit=[Shutdown(reason='影子测试组件已退出')])
    for cmd in commands
]))
if args.check:
    for cmd in commands:
        print(*cmd)
    raise SystemExit(0)
interface = Path('/sys/class/net') / args.channel
if not interface.is_dir() or (interface / 'type').read_text().strip() != '280':
    parser.error('未找到 CAN 接口，请检查 --channel')
if not int((interface / 'flags').read_text(), 0) & 1:
    parser.error('CAN 接口未启动')
print('候选记录', output, '，按 Ctrl+C 退出。', flush=True)
raise SystemExit(service.run())
PY
