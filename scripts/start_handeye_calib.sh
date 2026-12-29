#!/usr/bin/env bash
# One-command read-only eye-in-hand calibration launcher for PiPER + RealSense D435.
#
# Never enables motors or sends CAN motion commands.
# Default board: 12x9 chessboard squares => 11x8 inner corners, 15 mm square size.
#
# Examples:
#   ./scripts/start_handeye_calib.sh --check
#   ./scripts/start_handeye_calib.sh --cols 11 --rows 8 --square-mm 15
#   ./scripts/start_handeye_calib.sh --solve handeye_ws/runtime/calib_20261229-150000 --drop-outliers
#   ./scripts/start_handeye_calib.sh --apply handeye_ws/runtime/calib_20261229-150000
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-76}"
export ROS_LOCALHOST_ONLY=1

exec python3 - "$@" <<'PY'
import argparse
from datetime import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

root = Path(os.environ['PIPER_PROJECT_ROOT'])
parser = argparse.ArgumentParser(prog='scripts/start_handeye_calib.sh')
parser.add_argument('--can', default='can0', help='SocketCAN interface (read-only)')
parser.add_argument('--cols', type=int, default=11, help='Inner corner columns (12x9 squares -> 11)')
parser.add_argument('--rows', type=int, default=8, help='Inner corner rows (12x9 squares -> 8)')
parser.add_argument('--square-mm', type=float, default=15.0, help='Chessboard square size in mm')
parser.add_argument('--kinematic-model', choices=['pre_1_6_3', 'current'], default='pre_1_6_3')
parser.add_argument('--profile', default='1280x720x30', help='D435 RGB profile (default: 1280x720x30)')
parser.add_argument('--target-samples', type=int, default=25)
parser.add_argument('--dataset', type=Path, default=None, help='Dataset directory (auto-created if omitted)')
parser.add_argument('--auto', action='store_true', help='Keep arm enabled in CAN_CTRL, preview board, then gently auto-orbit')
parser.add_argument('--auto-go', action='store_true', help='With --auto, start orbit automatically 2.5s after board lock')
parser.add_argument('--speed-pct', type=int, default=25)
parser.add_argument('--max-deg-per-s', type=float, default=14.0)
parser.add_argument('--no-camera', action='store_true', help='Reuse an already-running D435 camera node')
parser.add_argument('--check', action='store_true', help='Offline check only; do not open camera or CAN')
parser.add_argument('--solve', type=Path, nargs='+', default=None, help='Run offline solver on 1+ dataset folders')
parser.add_argument('--drop-outliers', action='store_true', help='Auto-drop outlier samples during --solve')
parser.add_argument('--fit-joint-offsets', action='store_true', help='Jointly compensate J2-J5 mechanical zero offsets during --solve')
parser.add_argument('--apply', type=Path, default=None, help='Back up old .calib and apply solved candidate')
parser.add_argument('--method', default='AUTO', help='Solver method to apply (AUTO, BUNDLE_LM, PARK, ...)')
args = parser.parse_args()

if args.solve is not None:
    cmd = ['ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_handeye_calib', 'solve', '--dataset', *[str(p) for p in args.solve]]
    if args.drop_outliers:
        cmd.append('--drop-outliers')
    if args.fit_joint_offsets:
        cmd.append('--fit-joint-offsets')
    sys.exit(subprocess.call(cmd))

if args.apply is not None:
    cmd = [
        'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_handeye_calib', 'apply',
        '--dataset', str(args.apply), '--method', args.method,
    ]
    sys.exit(subprocess.call(cmd))

dataset = args.dataset or (root / 'handeye_ws/runtime' / f"calib_{datetime.now().strftime('%Y%m%d-%H%M%S')}")

cam_cmd = [
    'ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
    'enable_color:=true',
    'enable_depth:=false',
    'align_depth.enable:=false',
    'pointcloud.enable:=false',
    f'rgb_camera.color_profile:={args.profile}',
]
if args.auto:
    cap_cmd = [
        'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_handeye_calib', 'auto',
        '--dataset', str(dataset),
        '--can', args.can,
        '--cols', str(args.cols),
        '--rows', str(args.rows),
        '--square-mm', str(args.square_mm),
        '--kinematic-model', args.kinematic_model,
        '--speed-pct', str(args.speed_pct),
        '--max-deg-per-s', str(args.max_deg_per_s),
    ]
    if args.auto_go:
        cap_cmd.append('--auto-go')
    mode_desc = f'{args.kinematic_model} / CAN={args.can} (保持当前使能状态，先零运动预览，按 G 低速自动多角度拍照)'
else:
    cap_cmd = [
        'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_handeye_calib', 'capture',
        '--dataset', str(dataset),
        '--can', args.can,
        '--cols', str(args.cols),
        '--rows', str(args.rows),
        '--square-mm', str(args.square_mm),
        '--kinematic-model', args.kinematic_model,
        '--target-samples', str(args.target_samples),
    ]
    mode_desc = f'{args.kinematic_model} / CAN={args.can} (严格只读，不上电不发运动指令)'

print('=== PiPER 高精度手眼标定配置 ===')
print(f'  棋盘格:     {args.cols}x{args.rows} 内角点 (方格边长 {args.square_mm:g} mm)')
print(f'  机械臂模式: {mode_desc}')
print(f'  相机模式:   D435 纯 RGB {args.profile}')
print(f'  数据目录:   {dataset}')

if args.check:
    print('\n[离线检查通过] 将执行的命令:')
    if not args.no_camera:
        print('  1)', ' '.join(cam_cmd))
    print('  2)', ' '.join(cap_cmd))
    sys.exit(0)

cam_proc = None
try:
    if not args.no_camera:
        print('[1/2] 启动 RealSense D435 纯 RGB 流...', flush=True)
        cam_proc = subprocess.Popen(cam_cmd, start_new_session=True)
        time.sleep(2.5)
    print('[2/2] 启动只读可视化采集窗口...', flush=True)
    rc = subprocess.call(cap_cmd)
    sys.exit(rc)
except KeyboardInterrupt:
    pass
finally:
    if cam_proc is not None and cam_proc.poll() is None:
        try:
            os.killpg(cam_proc.pid, signal.SIGINT)
            cam_proc.wait(timeout=4.0)
        except Exception:
            try:
                os.killpg(cam_proc.pid, signal.SIGTERM)
            except Exception:
                pass
PY
