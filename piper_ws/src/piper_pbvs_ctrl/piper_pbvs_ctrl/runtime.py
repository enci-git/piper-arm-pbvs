"""Observation and shadow are consumers only. Control requires a separate owner process."""
import argparse
from contextlib import ExitStack
import json
import hashlib
import multiprocessing
import os
from pathlib import Path
import time
import yaml
import numpy as np

from .robot_interface import NAMES, check
from .vision.observation import Observation
from .state_monitor import StateMonitor, FrameCache
from .shadow import Planner, ShadowBackend
from .safety.permit import settings, transform, site_policy, confirm
from .handeye_loader import load_flange_from_camera


D435_PATH = '~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib'
D435_SHA256 = 'd1ec9f8483a19459b315523f95de8a13347287a635729d5e680ace3a2156b52d'


def calibration(path):
    check(path and Path(path).expanduser().is_file(), 'explicit calibration required')
    m, source = load_flange_from_camera(path)
    check(source != 'parameter_fallback', 'calibration fallback denied')
    print('Calibration:', source, flush=True)
    return transform(m)


def alignment_camera(path, approved=None):
    path = Path(path).expanduser()
    check(path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == D435_SHA256,
          'expected original piper_d435_eih.calib')
    matrix = calibration(str(path))
    if approved is not None:
        check(np.allclose(matrix, transform(approved), rtol=0, atol=1e-9),
              'site calibration differs from piper_d435_eih')
    return matrix


def observer(node, args, cfg, camera, stack, link=None, speed=None):
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    active = link is not None
    planner = Planner(cfg, camera) if camera is not None else None
    monitor = planner.monitor if planner else StateMonitor(cfg['joint_age'])
    status = node.create_publisher(String, '/pbvs/runtime/status', 1)
    sink = None
    if args.mode == 'shadow':
        file = Path(args.output).expanduser()
        sink = ShadowBackend(stack.enter_context(file.open('x', buffering=1)))
        node.get_logger().info(f'Shadow only: {file.resolve()}')
    obs = None
    last = None
    count = 0
    offset = time.time()-time.monotonic()

    def clear(reason):
        nonlocal obs, planner
        obs = None
        if active and count:
            raise RuntimeError(str(reason))
        if planner:
            planner.ctrl.reset()
            planner.obs = planner.last = None
        status.publish(String(data=json.dumps({'state':'WAITING', 'reason':str(reason)})))

    def vision(msg):
        nonlocal obs
        try:
            sample = Observation.parse(json.loads(msg.data), time.time(), cfg)
            check(obs is None or sample.stamp > obs.stamp, 'vision replay')
            obs = sample
        except (ValueError, TypeError, KeyError) as exc:
            clear(exc)

    def feedback(msg):
        try:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            monitor.add(time.time(), stamp, tuple(msg.position), msg.name)
        except (TypeError, ValueError) as exc:
            monitor.history.clear()
            clear(exc)

    def exchange(request):
        link.send(request)
        check(link.poll(cfg['joint_age']), 'driver timeout')
        return link.recv()

    def tick():
        nonlocal last, count
        wall, mono = time.time(), time.monotonic()
        if active:
            check(abs(wall-mono-offset) < cfg['pair_skew'], 'host clock jump')
            check(node.count_publishers('/vision/quality') == 1, 'vision source count')
            kind, stamp, q = exchange('sample')
            check(kind == 'state', 'owner protocol')
            if not monitor.history or stamp+offset > monitor.history[-1][0]:
                monitor.add(time.time(), stamp+offset, q)
            wall, mono = time.time(), time.monotonic()
        try:
            q = monitor.latest(wall)
            record = dict(state='READONLY', q_rad=q.tolist(), stamp=monitor.history[-1][0],
                          image_age_s=wall-obs.stamp if obs else None)
            if planner:
                check(obs is not None, 'waiting for valid observation')
                ref = planner.step(wall, mono, obs, speed)
                if ref is None:
                    if active and count:
                        raise RuntimeError('lost confirmed target')
                    status.publish(String(data=json.dumps({'state':'WAITING', 'reason':'confirm pose'})))
                    return
                record.update(state=args.mode.upper(), target=planner.goal,
                              tcp=planner.kin.forward_kinematics(q).t_base_tool[:3, 3].tolist())
                if active:
                    check(exchange((ref, obs.stamp-offset, planner.goal))[0] in
                          ('armed','accepted'), 'owner denied')
                else:
                    sink.submit(ref)
                count += 1
        except ValueError as exc:
            clear(exc)
            return
        status.publish(String(data=json.dumps(record, allow_nan=False)))
        if last is None or mono-last >= 1:
            node.get_logger().info(f'{args.mode}: {count} candidates, q={q.round(4)}')
            last = mono

    if active:
        check(node.resolve_topic_name('/vision/quality') == '/vision/quality',
              'control observation remapping forbidden')
    node.create_subscription(String, '/vision/quality', vision, 1)
    if not active:
        node.create_subscription(JointState, '/pbvs/measured/joints', feedback, qos_profile_sensor_data)
    node.create_timer(1/cfg['hz'], tick)


def passive(node, args, cfg, stack):
    # SocketCAN receiver only. No SDK construction, queries, enables or send calls.
    import can
    from sensor_msgs.msg import JointState
    from .hardware_backend.driver import exclusive
    from .hardware_backend.owner import LOCK
    import re
    check(re.fullmatch('can[0-9]+', args.channel), 'physical interface required')
    stack.enter_context(exclusive(LOCK))
    cache = FrameCache()
    check(node.resolve_topic_name('/pbvs/measured/joints') == '/pbvs/measured/joints',
          'measured feedback remapping forbidden')
    bus = can.interface.Bus(channel=args.channel, bustype='socketcan',
                            can_filters=[dict(can_id=k, can_mask=0x7ff, extended=False)
                                         for k in cache.PAIRS])
    stack.callback(bus.shutdown)
    output = node.create_publisher(JointState, '/pbvs/measured/joints', 1)

    def poll():
        for _ in range(128):
            msg = bus.recv(timeout=0)
            if msg is None:
                break
            cache.receive(msg)
        sample = cache.sample(time.time(), cfg['joint_age'], cfg['pair_skew'])
        if sample:
            stamp, q = sample
            state = JointState(name=list(NAMES), position=list(q))
            state.header.stamp.sec, state.header.stamp.nanosec = divmod(round(stamp*1e9), 10**9)
            output.publish(state)
    node.create_timer(.005, poll)


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from ament_index_python.packages import get_package_share_directory
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['readonly','shadow','control','reset','receive'])
    parser.add_argument('--calibration', default=D435_PATH)
    parser.add_argument('--channel')
    parser.add_argument('--config', default=str(Path(get_package_share_directory('piper_pbvs_ctrl')) /
                                               'config/shadow.yaml'))
    parser.add_argument('--output', default=f'shadow-{time.time_ns()}.jsonl')
    args = parser.parse_args(remove_ros_args()[1:])
    check(os.environ.get('ROS_DOMAIN_ID') == '76' and os.environ.get('ROS_LOCALHOST_ONLY') == '1',
          'require dedicated local domain 76')
    camera = link = speed = None
    with ExitStack() as stack:
        if args.mode in ('control','reset'):
            from .hardware_backend.owner import owner
            site, digest = site_policy()
            confirm(site, args.mode.upper())
            cfg = site['settings']
            camera, speed = transform(site['flange_from_optical']), site['speed_percent']
            if args.mode == 'control' and cfg.get('controller') == 'alignment':
                camera = alignment_camera(args.calibration, camera)
            ctx = multiprocessing.get_context('spawn')
            link, child = ctx.Pipe()
            proc = ctx.Process(target=owner, args=(child, digest, time.monotonic()+10,
                                                   args.mode == 'reset'))
            proc.start()
            child.close()

            def shutdown():
                try:
                    if proc.is_alive():
                        link.send(None)
                except (EOFError, BrokenPipeError, OSError):
                    pass
                finally:
                    link.close()
                    proc.join(site['limits']['stop_timeout']+3)
                check(proc.exitcode == 0, 'stop/driver fault: verify independent protections')
            stack.callback(shutdown)
            if args.mode == 'reset':
                return
            check(link.poll(site['limits']['stop_timeout']+5) and link.recv() == ('ready',),
                  'owner unavailable')
        else:
            cfg = settings(yaml.safe_load(Path(args.config).read_text()))
            if args.mode == 'shadow':
                loader = alignment_camera if cfg.get('controller') == 'alignment' else calibration
                camera = loader(args.calibration)
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('pbvs_'+args.mode)
        stack.callback(node.destroy_node)
        check(not node.get_parameter('use_sim_time').value, 'sim time forbidden')
        if args.mode == 'receive':
            passive(node, args, cfg, stack)
        else:
            observer(node, args, cfg, camera, stack, link, speed)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
