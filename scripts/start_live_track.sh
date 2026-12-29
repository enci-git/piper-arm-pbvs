#!/usr/bin/env bash
# Pragmatic real-robot PBVS launcher (Scheme 1):
# Default: 60 FPS RGB-only D435 + zero-hop pbvs_live_vision + 100 Hz smooth PBVS
# + hardened 4800bd8-derived CAN bridge (supports both four-color board and ArUco 582).
# Pass --with-depth to use the legacy depth-paired vision.py front end instead.
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$PIPER_PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-76}" ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1

exec python3 - "$@" <<'PY'
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, Shutdown, TimerAction
from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera

parser = argparse.ArgumentParser(
    prog='scripts/start_live_track.sh',
    description='Real-robot PBVS tracking launcher (four-color board or ArUco 582)',
)
parser.add_argument('--target', choices=['color', 'aruco'], default='color',
                    help='Target type: color (four-color board) or aruco (ID 582)')
parser.add_argument('--aruco-id', type=int, default=582, help='ArUco ID (default: 582)')
parser.add_argument('--width-mm', type=float, default=None, help='Target width in mm')
parser.add_argument('--height-mm', type=float, default=None, help='Target height in mm')
parser.add_argument('--controller', choices=['decoupled', 'smooth', 'dynamic'], default='decoupled',
                    help='decoupled (default, lever-free 100Hz), smooth (base-frame+FF), or dynamic (Alignment)')
parser.add_argument('--speed-profile', choices=['slow', 'dynamic'], default='slow',
                    help='slow (gentle first test) or dynamic (0.1 m/s tracking)')
parser.add_argument('--align', choices=['tcp', 'camera'], default='tcp',
                    help='Align robot end-effector TCP (tcp) or camera optical center (camera)')
parser.add_argument('--tcp-z', type=float, default=0.0,
                    help='TCP Z offset along flange +Z in meters (0.0=flange center, 0.1358=with gripper/pin)')
parser.add_argument('--standoff', type=float, default=0.29,
                    help='Hover distance in meters (default: 0.29 for both color and aruco)')
parser.add_argument('--can', default='can0', help='CAN interface (default: can0)')
parser.add_argument('--speed', type=int, default=None,
                    help='PiPER firmware speed percent 10..100 (default: 40 slow / 65 dynamic)')
parser.add_argument('--rgb-profile', default='640x480x60',
                    help='D435 RGB profile in fast RGB-only mode (default: 640x480x60)')
parser.add_argument('--no-lift', action='store_true', help='Skip startup lift to READY_POSE')
parser.add_argument('--with-depth', action='store_true',
                    help='Enable D435 depth stream + depth-paired vision.py (slower, 1280x720x30)')
parser.add_argument('--no-depth', action='store_true', help='(Deprecated alias; RGB-only is now default)')
parser.add_argument('--no-camera', action='store_true', help='Do not launch D435 camera (already running)')
parser.add_argument('--dry-run', action='store_true', help='Run tracker without publishing joint commands')
parser.add_argument('--show', action='store_true', help='Show live annotated OpenCV vision window while tracking')
parser.add_argument('--check', action='store_true', help='Offline check only; do not open CAN or camera')
parser.add_argument('-y', '--yes', action='store_true', help='Skip interactive y/N confirmation prompt')
args = parser.parse_args()

if not re.fullmatch(r'can[0-9]+', args.can):
    parser.error('请指定 can0 等物理 CAN 接口')

root = Path.cwd()
calib = root / 'handeye_ws/calibrations/piper_d435_eih.calib'
if not calib.is_file():
    raise SystemExit(f'缺少手眼标定文件: {calib}')
_, calib_desc = load_flange_from_camera(str(calib))

if args.target == 'color':
    width = args.width_mm if args.width_mm is not None else 114.0
    height = args.height_mm if args.height_mm is not None else 80.0
    standoff = args.standoff
    model = root / 'piper_ws/runtime/vision/best.onnx'
    if not model.is_file():
        raise SystemExit(f'缺少四色板模型: {model}，请先运行 ./scripts/build_runtime.sh')
else:
    width = args.width_mm if args.width_mm is not None else 50.0
    height = args.height_mm if args.height_mm is not None else 50.0
    standoff = args.standoff

speed_pct = args.speed if args.speed is not None else (40 if args.speed_profile == 'slow' else 60)
use_depth = bool(args.with_depth and not args.no_depth)

if use_depth:
    cam_cmd = ['./piper_ws/camera_vision/start_camera.sh']
    vision_cmd = [
        str(root / 'piper_ws/pbvs_sim/.venv/bin/python'), '-B',
        str(root / 'piper_ws/camera_vision/vision.py'),
        '--width-mm', str(width), '--height-mm', str(height),
        '--seconds', '0', '--require-depth',
    ]
    if args.target == 'aruco':
        vision_cmd.extend(['--aruco-id', str(args.aruco_id)])
    vision_cwd = str(root / 'piper_ws/camera_vision')
    vision_source = 'quality'
else:
    cam_cmd = [
        'ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
        'enable_color:=true', 'enable_depth:=false', 'align_depth.enable:=false',
        'pointcloud.enable:=false', f'rgb_camera.color_profile:={args.rgb_profile}',
    ]
    if args.target == 'color':
        # Use pbvs_sim venv Python so onnxruntime is available for YOLO four-color detector
        vision_cmd = [
            str(root / 'piper_ws/pbvs_sim/.venv/bin/python'), '-B',
            '-m', 'piper_pbvs_ctrl.live_vision',
            '--target', 'color', '--width-mm', str(width), '--height-mm', str(height),
        ]
    else:
        vision_cmd = [
            'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_live_vision',
            '--target', 'aruco', '--aruco-id', str(args.aruco_id),
            '--width-mm', str(width), '--height-mm', str(height),
        ]
    if args.show:
        vision_cmd.append('--show')
    vision_cwd = str(root)
    vision_source = 'pose'

bridge_cmd = [
    'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_live_bridge',
    '--can', args.can,
    '--speed', str(speed_pct),
    '--tcp-z', str(args.tcp_z),
]
if not args.no_lift:
    bridge_cmd.append('--lift')

track_cmd = [
    'ros2', 'run', 'piper_pbvs_ctrl', 'pbvs_live_track',
    '--calib', str(calib),
    '--controller', args.controller,
    '--speed-profile', args.speed_profile,
    '--align', args.align,
    '--tcp-z', str(args.tcp_z),
    '--standoff', str(standoff),
    '--hz', '50',
    '--vision-source', vision_source,
]
if args.dry_run:
    track_cmd.append('--dry-run')

ort_gpu = root / 'piper_ws/pbvs_sim/runtime/ort-gpu'
backend = os.environ.get('PBVS_BACKEND')
if not backend:
    if args.target == 'color' and not use_depth:
        if ort_gpu.is_dir():
            backend = 'cuda'
        else:
            venv_py = str(root / 'piper_ws/pbvs_sim/.venv/bin/python')
            has_ov = subprocess.run(
                [venv_py, '-c', 'import openvino'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            ).returncode == 0
            backend = 'openvino' if has_ov else 'cpu'
    else:
        backend = 'cpu'

print('=== PiPER 实机视觉追踪配置 ===')
print(f'  标靶:       {args.target} ({width} x {height} mm' +
      (f', ID={args.aruco_id})' if args.target == 'aruco' else f', 推理后端={backend})'))
print(f'  视觉模式:   {"深度对齐 1280x720x30" if use_depth else f"高帧率纯 RGB ({args.rgb_profile})"}')
align_desc = f'tcp(z={args.tcp_z:.4f}m)' if args.align == 'tcp' else 'camera'
print(f'  控制器:     {args.controller} (50Hz) / 档位={args.speed_profile} / 对准={align_desc} / 悬停={standoff:.2f} m')
print(f'  机械臂:     {args.can} / 固件速度={speed_pct}% / 启动抬臂={not args.no_lift} / dry_run={args.dry_run}')
print(f'  手眼标定:   {calib_desc}')

if args.check:
    print('\n[离线检查通过] 将执行的命令:')
    if not args.no_camera:
        print('  1)', ' '.join(cam_cmd))
    print('  2)', ' '.join(vision_cmd))
    print('  3)', ' '.join(bridge_cmd))
    print('  4)', ' '.join(track_cmd))
    raise SystemExit(0)

interface = Path('/sys/class/net') / args.can
if not interface.is_dir() or (interface / 'type').read_text().strip() != '280':
    raise SystemExit(f'未找到 CAN 接口 {args.can}，请先配置并拉起 SocketCAN')
if not int((interface / 'flags').read_text(), 0) & 1:
    raise SystemExit(f'CAN 接口 {args.can} 未处于 UP 状态')

if not args.yes:
    if not sys.stdin.isatty():
        raise SystemExit('非交互终端请显式确认后加 -y 运行')
    ans = input('\n确认周围安全、急停就绪且允许机械臂使能并运动？[y/N]: ').strip().lower()
    if ans not in ('y', 'yes'):
        raise SystemExit('已取消，未连接机械臂。')

vision_env = {
    'PIPER_VISION_ROOT': str(root / 'piper_ws/runtime/vision'),
    'PBVS_BACKEND': backend,
}
if backend == 'cuda' and ort_gpu.is_dir():
    prev_py = os.environ.get('PYTHONPATH', '')
    vision_env['PYTHONPATH'] = f'{ort_gpu}:{prev_py}' if prev_py else str(ort_gpu)
    gpu_libs = [str(p) for p in sorted((ort_gpu / 'nvidia').glob('*/lib')) if p.is_dir()]
    if gpu_libs:
        prev_ld = os.environ.get('LD_LIBRARY_PATH', '')
        vision_env['LD_LIBRARY_PATH'] = ':'.join(gpu_libs + ([prev_ld] if prev_ld else []))

actions = []
if not args.no_camera:
    actions.append(ExecuteProcess(
        cmd=cam_cmd,
        output='screen',
        on_exit=[Shutdown(reason='相机进程已退出')],
    ))

actions.append(ExecuteProcess(
    cmd=vision_cmd,
    cwd=vision_cwd,
    additional_env=vision_env,
    output='screen',
    on_exit=[Shutdown(reason='视觉进程已退出')],
))

actions.append(ExecuteProcess(
    cmd=bridge_cmd,
    output='screen',
    on_exit=[Shutdown(reason='机械臂 CAN 桥接已退出')],
))

delay_s = 0.8 if args.no_lift else 4.2
actions.append(TimerAction(
    period=delay_s,
    actions=[ExecuteProcess(
        cmd=track_cmd,
        output='screen',
        on_exit=[Shutdown(reason='PBVS 追踪节点已退出')],
    )],
))

service = LaunchService(argv=[])
service.include_launch_description(LaunchDescription(actions))
print('\n正在启动，按 Ctrl+C 安全停止并退出...', flush=True)
raise SystemExit(service.run())
PY
