"""Observation and shadow are consumers only. Control requires a separate owner process."""
import argparse
from contextlib import ExitStack
import json
import hashlib
import multiprocessing
import os
import sys
from pathlib import Path
import time
import yaml
import numpy as np

from .robot_interface import NAMES, check
from .vision.observation import Observation
from .state_monitor import StateMonitor, FrameCache
from .shadow import BoundaryPreview, Planner, ShadowBackend
from .safety.permit import settings, transform, site_policy, confirm
from .handeye_loader import load_flange_from_camera


D435_PATH = '~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib'
D435_SHA256 = 'd1ec9f8483a19459b315523f95de8a13347287a635729d5e680ace3a2156b52d'


# D435 PARK result already expressed in the colour optical frame. A known
# digest identifies the input only. Control still requires a matching site.
PARK_SHA256 = 'd2233e89f731219209c4b4750697aa757b57689a1f38720f806b858dd7b38d1a'


def calibration(path):
    check(path and Path(path).expanduser().is_file(), 'explicit calibration required')
    m, source = load_flange_from_camera(path)
    check(source != 'parameter_fallback', 'calibration fallback denied')
    print('Calibration:', source, file=sys.stderr, flush=True)
    return transform(m)


def alignment_camera(path, approved=None, *, expected=D435_SHA256):
    path = Path(path).expanduser()
    check(path.is_file(), f'missing calibration: {path}')
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    check(digest in (D435_SHA256, PARK_SHA256) and digest == expected,
          f'calibration SHA256 mismatch: {path} actual={digest} expected={expected}')
    matrix = calibration(str(path))
    if approved is not None:
        check(np.allclose(matrix, transform(approved), rtol=0, atol=1e-9),
              'site calibration differs from piper_d435_eih')
    return matrix


def shadow_camera(path):
    path = Path(path).expanduser()
    check(path.is_file(), f'missing calibration: {path}')
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    return alignment_camera(path, expected=digest)


def control_camera(site, path):
    expected = site.get('calibration_sha256', D435_SHA256)
    return alignment_camera(path, site['flange_from_optical'], expected=expected)


def read_settings(path):
    path = Path(path).expanduser()
    cfg = yaml.safe_load(path.read_text())
    check(isinstance(cfg, dict), f'invalid settings file: {path}')
    return settings(cfg)


def check_latch_directory(latch):
    directory = latch.parent
    check(directory.is_dir() and not directory.is_symlink()
          and os.access(directory, os.W_OK | os.X_OK),
          f'missing or unwritable latch directory: {directory}')


def check_draft(site, path):
    """Validate a draft without loading it as an authorization."""
    from .safety.permit import validate

    def missing(obj, prefix=''):
        if isinstance(obj, dict):
            for key, value in obj.items():
                yield from missing(value, prefix + str(key) + '.')
        elif obj is None:
            yield prefix.rstrip('.')

    check(isinstance(site, dict), 'expected site mapping')
    fields = [key for key in missing(site) if key != 'expires_unix']
    check(not fields, 'unset: ' + ', '.join(fields))
    validate(site)
    if site['settings'].get('controller') == 'alignment':
        control_camera(site, path)


def preflight(path, joints=None, config=None, draft=None):
    """Offline diagnostics only. No SDK, CAN or ROS node."""
    from .kinematics import PiperKinematics
    from .safety.permit import validate
    from .safety.supervisor import SafetySupervisor
    from .shadow import kinematics
    from .hardware_backend.owner import LATCH
    from importlib.metadata import version, PackageNotFoundError
    report = {'offline_only': True, 'motion_authorized': False, 'joints_supplied': joints is not None}
    errors = (ValueError, TypeError, KeyError, OSError, yaml.YAMLError)
    try:
        check_latch_directory(LATCH)
        report['stop_latched'] = os.path.lexists(LATCH)
    except errors as exc:
        report['latch_error'] = str(exc)
    try:
        report['piper_sdk'] = version('piper_sdk')
        check(report['piper_sdk'] == '0.6.2', 'expected piper_sdk 0.6.2')
        report['python_can'] = version('python-can')
    except (PackageNotFoundError, ValueError) as exc:
        report['dependency_error'] = str(exc)
    planning_kin = PiperKinematics()
    if config is not None:
        try:
            cfg = read_settings(config)
            report['shadow_config'] = str(Path(config).expanduser().resolve())
            report['shadow_settings'] = cfg
            if 'motor_replies' in cfg:
                planning_kin = kinematics(cfg)
                report['planning_speed_rad_s'] = planning_kin.max_joint_vel.tolist()
        except errors as exc:
            report['shadow_error'] = str(exc)
    if draft is not None:
        try:
            check_draft(yaml.safe_load(Path(draft).expanduser().read_text()), path)
            report['draft_validation'] = 'structure and calibration only'
        except errors as exc:
            report['draft_error'] = str(exc)
    try:
        camera = shadow_camera(path)
        report['calibration_sha256'] = hashlib.sha256(Path(path).expanduser().read_bytes()).hexdigest()
        report['optical_translation_m'] = camera[:3, 3].tolist()
    except (ValueError, OSError) as exc:
        report['calibration_error'] = str(exc)
    try:
        site, _ = site_policy()
        report['control_settings'] = site['settings']
        if site['settings'].get('controller') == 'alignment':
            control_camera(site, path)
        if joints is not None:
            guard = SafetySupervisor(validate(site), kinematics(site['settings']))
            guard.inside(np.asarray(joints, dtype=float))
    except errors as exc:
        report['site_error'] = str(exc)
    if joints is not None:
        try:
            from .kinematics import describe_start
            report['planning_issues'] = planning_kin.planning_issues(joints)
            report['startup_diagnostics'] = describe_start(planning_kin, joints)
        except ValueError as exc:
            report['joint_error'] = str(exc)
    return report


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
        check(not active, 'shadow cannot own hardware')
        if planner.alignment:
            planner.ctrl = BoundaryPreview(planner.kin, camera, cfg)
        file = Path(args.output).expanduser()
        node.get_logger().info('Shadow settings: ' + json.dumps(cfg, sort_keys=True))
        sink = ShadowBackend(stack.enter_context(file.open('x', buffering=1)))
        node.get_logger().info(f'Shadow only: {file.resolve()}')
    obs = None
    last = None
    count = 0
    offset = time.time()-time.monotonic()

    def clear(reason, **details):
        nonlocal obs, planner
        obs = None
        if active and count:
            raise RuntimeError(str(reason))
        if planner:
            planner.ctrl.reset()
            planner.obs = planner.last = planner.goal = None
        status.publish(String(data=json.dumps({'state':'WAITING', 'reason':str(reason), **details})))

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
            preview = False
            if planner and planner.alignment:
                issues = planner.kin.planning_issues(q)
                preview = sink is not None and planner.ctrl.accepts(issues)
                if preview:
                    record.update(joints=issues, diagnostic_only=True)
                elif issues:
                    # Do not integrate references or retain stale targets while waiting.
                    outside = any(issue['kind'] == 'model' for issue in issues)
                    reason = 'outside model limits' if outside else 'outside planning margin'
                    if active:
                        raise RuntimeError(f'{reason}: {issues}')
                    clear(reason, joints=issues, q_rad=q.tolist(),
                          tcp=planner.kin.forward_kinematics(q).t_base_tool[:3, 3].tolist())
                    return
            if planner:
                check(obs is not None, 'waiting for valid observation')
                ref = planner.step(wall, mono, obs, speed)
                if ref is None:
                    if active and count:
                        raise RuntimeError('lost confirmed target')
                    status.publish(String(data=json.dumps({'state':'WAITING', 'reason':'confirm pose'})))
                    return
                record.update(state="SHADOW_PREVIEW" if preview else args.mode.upper(), target=planner.goal,
                              tcp=planner.kin.forward_kinematics(q).t_base_tool[:3, 3].tolist())
                if active:
                    check(exchange((ref, obs.stamp-offset, planner.goal))[0] in
                          ('armed','accepted'), 'owner denied')
                else:
                    sink.submit(ref, preview=preview)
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


def startup_switch(mode, site, requested=False):
    enabled = mode == 'control' and site.get('allow_mode_switch') is True
    check(not requested or enabled, 'mode switch not approved')
    return enabled


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from ament_index_python.packages import get_package_share_directory
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['preflight','readonly','shadow','control','reset','receive'])
    parser.add_argument('--calibration', default=D435_PATH)
    parser.add_argument('--channel')
    parser.add_argument('--initialize', action='store_true', help='enable and move to ready before control')
    parser.add_argument('--switch-mode', action='store_true',
                        help='control only: request approved teaching exit and CAN MOVE J')
    parser.add_argument('--joints-rad', type=float, nargs=6)
    parser.add_argument('--site-draft', help='preflight only, never used for control')
    parser.add_argument('--config', help='shadow and observation settings YAML')
    parser.add_argument('--output', help='shadow JSONL output path')
    args = parser.parse_args(remove_ros_args()[1:])
    if args.initialize and args.mode not in ('control', 'preflight'):
        parser.error('--initialize requires control or offline preflight')
    if args.switch_mode and args.mode != 'control':
        parser.error('--switch-mode only applies to control')
    if args.config and args.mode in ('control', 'reset'):
        parser.error('control/reset use only /etc/piper-pbvs/site.yaml, not --config')
    if (args.joints_rad is not None or args.site_draft) and args.mode != 'preflight':
        parser.error('--joints-rad and --site-draft are for offline preflight only')
    if args.mode == 'receive' and not args.channel:
        parser.error('receive requires --channel')
    if args.channel and args.mode != 'receive':
        parser.error('--channel applies only to receive')
    if args.output and args.mode != 'shadow':
        parser.error('--output applies only to shadow')
    args.output = args.output or f'shadow-{time.time_ns()}.jsonl'
    args.config = args.config or str(Path(get_package_share_directory('piper_pbvs_ctrl')) /
                                     'config/shadow.yaml')
    if args.mode == 'preflight':
        report = preflight(args.calibration, args.joints_rad, args.config, args.site_draft)
        if args.initialize and not report.get('site_error'):
            try:
                from .hardware_backend.initialize import validate_goal, plan
                from .shadow import kinematics
                from .safety.supervisor import SafetySupervisor
                from .safety.permit import validate
                site, _ = site_policy()
                guard = SafetySupervisor(validate(site), kinematics(site['settings']))
                report['ready_rad'] = validate_goal(guard).tolist()
                if args.joints_rad is not None:
                    from .kinematics import initialization_issues, describe_start
                    q = np.asarray(args.joints_rad)
                    report['tracking_issues_at_start'] = guard.kin.planning_issues(q)
                    report['planning_issues'] = initialization_issues(guard.kin, q)
                    report['startup_diagnostics'] = describe_start(guard.kin, q, guard.limits, initialize=True)
                    _, report['estimated_move_seconds'] = plan(guard, q)
            except (ValueError, KeyError, OSError) as exc:
                report['initialization_error'] = str(exc)
        print(json.dumps(report, indent=2, ensure_ascii=False))
        return int(bool(report.get('planning_issues') or report.get('stop_latched')
                        or any(key.endswith('_error') for key in report)))
    check(os.environ.get('ROS_DOMAIN_ID') == '76' and os.environ.get('ROS_LOCALHOST_ONLY') == '1',
          'require dedicated local domain 76')
    camera = link = speed = None
    with ExitStack() as stack:
        if args.mode != 'reset':
            rclpy.init()
            stack.callback(rclpy.try_shutdown)
            node = rclpy.create_node('pbvs_'+args.mode)
            stack.callback(node.destroy_node)
            check(not node.get_parameter('use_sim_time').value, 'sim time forbidden')
        if args.mode in ('control','reset'):
            from .hardware_backend.owner import owner, LATCH
            site, digest = site_policy()
            args.switch_mode = startup_switch(args.mode, site, args.switch_mode)
            cfg = site['settings']
            camera, speed = transform(site['flange_from_optical']), site['speed_percent']
            if args.mode == 'control' and cfg.get('controller') == 'alignment':
                camera = control_camera(site, args.calibration)
            check_latch_directory(LATCH)
            check(os.path.lexists(LATCH) == (args.mode == 'reset'),
                  'stop latch present' if args.mode == 'control' else 'nothing to reset')
            if args.mode == 'control':
                # Complete DDS discovery before creating a hardware owner or a latch.
                end = time.monotonic() + 3
                while node.count_publishers('/vision/quality') == 0 and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)
                check(node.count_publishers('/vision/quality') == 1, 'expected one /vision/quality publisher')
                print('Local control settings:', json.dumps(cfg, sort_keys=True), flush=True)
            action = 'SWITCH_AND_CONTROL' if args.switch_mode else args.mode.upper()
            if args.initialize:
                from .hardware_backend.initialize import READY
                from .hardware_backend.start_wait import passive_start
                from .hardware_backend.owner import LOCK
                try:
                    passive_start(site, LOCK)
                except (ValueError, OSError) as exc:
                    print(f'启动前只读检查失败：{exc}', file=sys.stderr)
                    return 1
                rclpy.spin_once(node, timeout_sec=.05)
                check(node.count_publishers('/vision/quality') == 1, 'vision publisher changed')
                check(site_policy()[1] == digest and not os.path.lexists(LATCH),
                      'configuration or stop latch changed while waiting')
                print('Automatic enable and joint move to', READY, 'rad before visual tracking', flush=True)
                action = 'ENABLE_MOVE_AND_TRACK'
            confirm(site, action)
            ctx = multiprocessing.get_context('spawn')
            link, child = ctx.Pipe()
            proc = ctx.Process(target=owner, args=(child, digest, time.monotonic()+10,
                                                   args.mode == 'reset', args.switch_mode, args.initialize))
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
            check(link.poll(site['limits']['stop_timeout']+(15 if args.switch_mode else 5)), 'owner timeout')
            reply = link.recv()
            end = time.monotonic() + 70
            while args.initialize and reply == ('initializing',):
                check(time.monotonic() < end, 'initialization timeout')
                link.send(('continue',))
                check(link.poll(3 + site['limits']['stop_timeout']), 'initialization feedback timeout')
                reply = link.recv()
            check(reply == ('ready',), f'owner unavailable: {reply}')
        else:
            cfg = read_settings(args.config)
            if args.mode == 'shadow':
                loader = shadow_camera if cfg.get('controller') == 'alignment' else calibration
                camera = loader(args.calibration)
        if args.mode == 'receive':
            passive(node, args, cfg, stack)
        else:
            observer(node, args, cfg, camera, stack, link, speed)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
