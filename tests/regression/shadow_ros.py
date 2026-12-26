"""ROS transport smoke test. Only synthetic feedback/quality in a private topic namespace."""
from argparse import Namespace
from contextlib import ExitStack
import json
import sys
from pathlib import Path
import tempfile
import time

import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml
from piper_pbvs_ctrl.runtime import observer, shadow_camera
from piper_pbvs_ctrl.robot_interface import NAMES

root = Path(__file__).resolve().parents[2]
profile = 'shadow_aruco.yaml' if '--aruco' in sys.argv else 'shadow.yaml'
cfg = yaml.safe_load((root/'piper_ws/src/piper_pbvs_ctrl/config'/profile).read_text())
camera = shadow_camera(str(root/'handeye_ws/calibrations/piper_d435_eih.calib'))
prefix = '/test_'+str(time.time_ns())
topics = ['/vision/quality','/pbvs/measured/joints','/pbvs/runtime/status']
args = ['--ros-args']
for key in topics:
    args.extend(['-r', key+':='+prefix+key])
rclpy.init(args=args)
with ExitStack() as stack:
    stack.callback(rclpy.try_shutdown)
    node = rclpy.create_node('isolated_shadow_test')
    stack.callback(node.destroy_node)
    read_only = rclpy.create_node('isolated_readonly_test')
    stack.callback(read_only.destroy_node)
    observer(read_only, Namespace(mode='readonly'), cfg, None, stack)
    statuses = []
    source = rclpy.create_node('observations')
    stack.callback(source.destroy_node)
    out = Path(tempfile.mkdtemp())/'shadow.jsonl'
    observer(node, Namespace(mode='shadow',output=out), cfg, camera, stack)
    assert all(name.startswith(prefix) or name in ('/rosout','/parameter_events')
               for name, _ in node.get_publisher_names_and_types_by_node(node.get_name(), '/'))
    source.create_subscription(String, topics[2], lambda m: statuses.append(json.loads(m.data)['state']), 10)
    joint = source.create_publisher(JointState, topics[1], 1)
    vision = source.create_publisher(String, topics[0], 1)
    def pump(valid, pose=None):
        state = JointState(name=list(NAMES), position=pose if pose is not None else [0.,1.45,-1.35,0.,.78,0.])
        state.header.stamp = source.get_clock().now().to_msg()
        joint.publish(state)
        quality = dict(source='live', stamp=time.time()-.03, state='TRACKING',
                       status='valid' if valid else 'invalid', depth_status='valid',
                       frame_id=cfg['frame'], x_m=0.,y_m=0.,z_m=.3,qx=0.,qy=0.,qz=0.,qw=1.,
                       depth_minus_pnp_mm=0., depth_m=.3, reprojection_px=.5,sync_dt_ms=0.)
        if 'aruco_id' in cfg:
            quality.update({k:cfg[k] for k in ('aruco_id','aruco_dict','board_mm','intrinsics_sha256')})
        vision.publish(String(data=json.dumps(quality)))
        until = time.monotonic()+.01
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.002)
            rclpy.spin_once(read_only,timeout_sec=0.)
            rclpy.spin_once(source,timeout_sec=0.)
    for _ in range(40):
        pump(True, [0., -.09, 0., 0., 0., 0.])
    assert 'WAITING' in statuses and not out.read_text()
    for _ in range(40):
        pump(True, [0.]*6)
    previews = [json.loads(x) for x in out.read_text().splitlines()]
    assert 'SHADOW_PREVIEW' in statuses and previews
    assert all(x['diagnostic_only'] and x['q'][1] >= 0 >= x['q'][2] for x in previews)
    for _ in range(90):
        pump(True)
    for _ in range(10):
        pump(False)
    rows = out.read_text().splitlines()
    assert len(rows) >= len(previews) + 5
    assert not json.loads(rows[-1]).get('diagnostic_only')
    assert all(json.loads(x)['speed_percent'] is None for x in rows)
    for _ in range(25):
        pump(False)
    assert rows == out.read_text().splitlines()
    assert {'READONLY','SHADOW','WAITING'}.issubset(statuses)
    print('observed',sorted(set(statuses)))
    print('shadow candidates',len(rows),'loss inhibits recording; no command publisher')
