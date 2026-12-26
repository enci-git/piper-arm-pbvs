"""Real D435 visual front end, with deterministic rosbag processing."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import signal
import math
import os
import hashlib
import sqlite3
import sys
from threading import Lock, Thread
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import message_filters
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

vision_root = Path(os.environ.get('PIPER_VISION_ROOT', Path(__file__).resolve().parents[1] / 'pbvs_sim'))
sys.path.insert(0, str(vision_root))
from vision_core import ObservationState, TargetEstimator

PREFIX = '/camera/camera/'
RGB = PREFIX + 'color/image_raw'
DEPTH = PREFIX + 'aligned_depth_to_color/image_raw'
INFO = PREFIX + 'color/camera_info'
FIELDS = ['wall', 'stamp', 'status', 'state', 'confidence', 'reprojection_px',
          'x_m', 'y_m', 'z_m', 'depth_m', 'depth_status', 'sync_dt_ms',
          'pnp_depth_at_sample_m', 'depth_minus_pnp_mm', 'qx', 'qy', 'qz', 'qw',
          'rx_deg', 'ry_deg', 'rz_deg', 'driver_pnp_z_m', 'processing_ms', 'source']


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec / 1e9


def camera_info(message):
    return dict(k=list(message.k), d=list(message.d), model=message.distortion_model)


class Recorder:
    def __init__(self, args, calibration):
        name = args.label or time.strftime('%Y%m%d-%H%M%S')
        self.directory = Path('records') / name
        self.directory.mkdir(parents=True, exist_ok=False)
        self.file = (self.directory / 'measurements.csv').open('w', newline='', buffering=1)
        self.writer = csv.DictWriter(self.file, fieldnames=FIELDS, extrasaction='ignore')
        self.writer.writeheader()
        self.counts = Counter()
        self.last_preview = 0.
        self.metadata = dict(calibration, aruco_id=args.aruco_id, board=args.board, square_mm=args.square_mm,
                             width_mm=args.width_mm, height_mm=args.height_mm,
                             stale_seconds=args.stale_seconds,
                             source='controlled_mask_replay' if args.mask else ('rosbag' if args.bag else 'live'),
                             bag=args.bag, mask_seconds=args.mask, opencv_threads=1)
        self.write_metadata(None)

    def write_metadata(self, driver):
        if driver:
            self.metadata.update(driver_k=driver['k'], driver_d=driver['d'])
        (self.directory / 'calibration.json').write_text(json.dumps(self.metadata, indent=2))

    def save(self, result, preview):
        self.writer.writerow(result)
        self.counts[result['status']] += 1
        if preview is not None and time.monotonic() - self.last_preview >= 2:
            text = result['state'] + ' / ' + result['status']
            cv2.putText(preview, text, (12, 25), 0, .6, (0, 255, 255), 1)
            if result['status'] == 'valid':
                xyz = ', '.join(f'{result[k]:.3f}' for k in ('x_m', 'y_m', 'z_m'))
                cv2.putText(preview, 'XYZ m: ' + xyz, (12, 50), 0, .6, (0, 255, 255), 1)
            cv2.imwrite(str(self.directory / 'latest.png'), preview)
            self.last_preview = time.monotonic()

    def close(self, diagnostics):
        self.file.close()
        diagnostics['counts'] = dict(self.counts)
        (self.directory / 'diagnostics.json').write_text(json.dumps(diagnostics, indent=2))
        (self.directory / 'summary.json').write_text(json.dumps(dict(self.counts), indent=2))
        print(self.directory, dict(self.counts), flush=True)


def offline_rgb(args, estimator, recorder):
    bridge = CvBridge()
    state = ObservationState(args.stale_seconds)
    counts = dict(source='rosbag_all_rgb', rgb=0, paired=0)
    for path in sorted(Path(args.bag).glob('*.db3')):
        connection = sqlite3.connect('file:' + str(path.resolve()) + '?mode=ro', uri=True)
        topics = {name: i for i, name in connection.execute('select id,name from topics')}
        driver = None
        data = connection.execute('select data from messages where topic_id=? limit 1', (topics[INFO],)).fetchone()
        if data:
            driver = camera_info(deserialize_message(data[0], CameraInfo))
        recorder.write_metadata(driver)
        depths = {}
        for data, in connection.execute('select data from messages where topic_id=?', (topics[DEPTH],)):
            m = deserialize_message(data, Image)
            depths[stamp(m)] = m
        first = None
        previous_state = 'LOST'
        for data, in connection.execute('select data from messages where topic_id=? order by timestamp', (topics[RGB],)):
            rgb = deserialize_message(data, Image)
            t = stamp(rgb)
            if first is None:
                first = t
            depth = depths.get(t)
            image = bridge.imgmsg_to_cv2(rgb, 'bgr8')
            z = bridge.imgmsg_to_cv2(depth, 'passthrough') if depth is not None else None
            measured, preview = estimator.measure(image, z, depth.encoding if depth is not None else '',
                                                  0. if depth is not None else None, driver, stamp=t)
            current = state.update(t, measured['status'] == 'valid')
            measured.update(wall=time.monotonic(), stamp=t, source='rosbag_all_rgb', state=current)
            recorder.save(measured, preview)
            if current != previous_state:
                cv2.putText(preview, f'{current} at {t-first:.2f}s', (12, 80), 0, .6, (0,255,255), 1)
                cv2.imwrite(str(recorder.directory / f'event-{counts["rgb"]:04d}-{current}.png'), preview)
            previous_state = current
            counts['rgb'] += 1
            counts['paired'] += int(depth is not None)
            if counts['rgb'] % 100 == 0:
                print('RGB processed', counts['rgb'], flush=True)
        connection.close()
    return counts


def offline(args, estimator, recorder):
    """Match recorded headers before processing; no live DDS transport is involved."""
    db_files = sorted(Path(args.bag).glob('*.db3'))
    if not db_files:
        raise ValueError('Expected a rosbag2 sqlite3 directory')
    bridge = CvBridge()
    state = ObservationState(args.stale_seconds)
    diagnostics = dict(source='rosbag', matched=0, unmatched_depth=0, masked=0)
    first_stamp = None
    for path in db_files:
        connection = sqlite3.connect('file:' + str(path.resolve()) + '?mode=ro', uri=True)
        topics = {name: i for i, name in connection.execute('select id,name from topics')}
        driver = None
        if INFO in topics:
            data = connection.execute('select data from messages where topic_id=? limit 1', (topics[INFO],)).fetchone()
            if data:
                driver = camera_info(deserialize_message(data[0], CameraInfo))
        recorder.write_metadata(driver)
        colors = []
        for rowid, data in connection.execute('select id,data from messages where topic_id=? order by timestamp', (topics[RGB],)):
            message = deserialize_message(data, Image)
            colors.append((stamp(message), rowid))
        timestamps = np.array([v[0] for v in colors])
        for data, in connection.execute('select data from messages where topic_id=? order by timestamp', (topics[DEPTH],)):
            depth = deserialize_message(data, Image)
            t = stamp(depth)
            if not len(timestamps):
                diagnostics['unmatched_depth'] += 1
                continue
            i = int(np.argmin(np.abs(timestamps - t)))
            delta = abs(timestamps[i] - t)
            if delta > .07:
                diagnostics['unmatched_depth'] += 1
                continue
            rgb_data = connection.execute('select data from messages where id=?', (colors[i][1],)).fetchone()[0]
            rgb = deserialize_message(rgb_data, Image)
            image = bridge.imgmsg_to_cv2(rgb, 'bgr8')
            if first_stamp is None:
                first_stamp = t
            relative = t - first_stamp
            if args.mask and args.mask[0] <= relative < args.mask[1]:
                image[:] = 0
                diagnostics['masked'] += 1
            measured, preview = estimator.measure(image, bridge.imgmsg_to_cv2(depth, 'passthrough'),
                                                   depth.encoding, delta * 1000, driver, stamp=t)
            measured.update(wall=time.monotonic(), stamp=t, source=recorder.metadata['source'],
                            state=state.update(t, measured['status'] == 'valid'))
            recorder.save(measured, preview)
            diagnostics['matched'] += 1
            if diagnostics['matched'] % 50 == 0:
                print('Matched and processed', diagnostics['matched'], flush=True)
        connection.close()
    return diagnostics


def live(args, estimator, recorder):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('d435_target_vision')
    # RGB, depth and CameraInfo may have different QoS. Late publishers
    # must still match when the camera is started after this process.
    def input_qos(topic):
        pubs = node.get_publishers_info_by_topic(topic)
        reliable = pubs and all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs)
        return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE if reliable
                          else ReliabilityPolicy.BEST_EFFORT)

    profiles = {topic: input_qos(topic) for topic in (RGB, DEPTH, INFO)}
    bridge = CvBridge()
    lock = Lock()
    latest = {}
    diagnostics = dict(source='live', synchronization='exact header timestamps for aligned D435', transport={k: v.reliability.name for k, v in profiles.items()}, stale_seconds=args.stale_seconds, received=dict(rgb=0, depth=0, pairs=0),
                       state_heartbeats={}, transitions=[])
    state = ObservationState(args.stale_seconds)
    valid_pub = node.create_publisher(Bool, '/vision/target_valid', 10)
    state_pub = node.create_publisher(String, '/vision/target_state', 10)
    pose_pub = node.create_publisher(PoseStamped, '/vision/target_pose_camera', 10)
    quality_pub = node.create_publisher(String, '/vision/quality', 10)
    preview_pub = node.create_publisher(Image, '/vision/annotated_image', 1)

    def receive_rgb(message):
        with lock:
            diagnostics['received']['rgb'] += 1
            latest['rgb'] = message

    def receive_depth(message):
        diagnostics['received']['depth'] += 1

    def receive_pair(rgb, depth):
        with lock:
            diagnostics['received']['pairs'] += 1
            latest['pair'] = (rgb, depth)

    def receive_info(message):
        with lock:
            latest['info'] = message

    def heartbeat():
        with lock:
            current = state.update(time.monotonic())
        history = diagnostics['state_heartbeats']
        history[current] = history.get(current, 0) + 1
        events = diagnostics['transitions']
        if not events or events[-1]['state'] != current:
            events.append(dict(wall=time.monotonic(), state=current))
        valid_pub.publish(Bool(data=current == 'TRACKING'))
        state_pub.publish(String(data=current))

    rgb_sub = message_filters.Subscriber(node, Image, RGB, qos_profile=profiles[RGB])
    depth_sub = message_filters.Subscriber(node, Image, DEPTH, qos_profile=profiles[DEPTH])
    rgb_sub.registerCallback(receive_rgb)
    depth_sub.registerCallback(receive_depth)
    synchronizer = message_filters.TimeSynchronizer([rgb_sub, depth_sub], 30)
    synchronizer.registerCallback(receive_pair)
    info_sub = node.create_subscription(CameraInfo, INFO, receive_info, profiles[INFO])
    timer = node.create_timer(.1, heartbeat)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = Thread(target=executor.spin, daemon=True)
    stop = False

    def request_stop(signum, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    worker.start()
    deadline = float("inf") if args.seconds == 0 else time.monotonic() + args.seconds
    last_stamp = None
    metadata_written = False
    last_preview = 0.
    try:
        while not stop and time.monotonic() < deadline:
            with lock:
                info = latest.get('info')
                pair = latest.get('pair')
                rgb = pair[0] if args.require_depth and pair else latest.get('rgb')
                depth = pair[1] if pair and rgb is not None and abs(stamp(pair[0]) - stamp(rgb)) < .001 else None
            if info is None or rgb is None or (args.require_depth and depth is None):
                time.sleep(.01)
                continue
            t = stamp(rgb)
            if t == last_stamp:
                time.sleep(.005)
                continue
            last_stamp = t
            driver = camera_info(info)
            if not metadata_written:
                recorder.write_metadata(driver)
                metadata_written = True
            image = bridge.imgmsg_to_cv2(rgb, 'bgr8')
            z = bridge.imgmsg_to_cv2(depth, 'passthrough') if depth is not None else None
            measured, preview = estimator.measure(image, z, depth.encoding if depth else '',
                                                   abs(stamp(depth) - t) * 1000 if depth else None, driver, stamp=t)
            # Reception timestamps and wall clock are distinct during rosbag replay.
            age = node.get_clock().now().nanoseconds / 1e9 - t
            if not args.replay and age > 1.:
                measured['status'] = 'stale_image'
            with lock:
                tracking = state.update(time.monotonic(), measured['status'] == 'valid')
            measured.update(wall=time.monotonic(), stamp=t, source='replay' if args.replay else 'live',
                            frame_id=rgb.header.frame_id, state=tracking,
                            intrinsics_sha256=args.intrinsics_sha256,
                            board_mm=[args.width_mm, args.height_mm], confidence_gate=args.confidence,
                            weights_sha256=estimator.weights_digest)
            if args.aruco_id is not None:
                measured.update(aruco_id=args.aruco_id, aruco_dict='DICT_ARUCO_ORIGINAL')
            if tracking == 'TRACKING' and measured['status'] == 'valid':
                pose = PoseStamped()
                pose.header = rgb.header
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = [measured[k] for k in ('x_m', 'y_m', 'z_m')]
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = [measured[k] for k in ('qx', 'qy', 'qz', 'qw')]
                pose_pub.publish(pose)
            quality_pub.publish(String(data=json.dumps(measured)))
            recorder.save(measured, preview)
            if preview_pub.get_subscription_count() and time.monotonic() - last_preview >= .2:
                msg = bridge.cv2_to_imgmsg(preview, 'bgr8')
                msg.header = rgb.header
                preview_pub.publish(msg)
                last_preview = time.monotonic()
    finally:
        valid_pub.publish(Bool(data=False))
        state_pub.publish(String(data='LOST'))
        executor.shutdown(timeout_sec=3.)
        worker.join(timeout=3.)
        node.destroy_node()
        rclpy.try_shutdown()
    return diagnostics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aruco-id', type=int)
    parser.add_argument('--confidence', type=float, default=.25)
    parser.add_argument('--board', nargs=2, type=int)
    parser.add_argument('--square-mm', type=float)
    parser.add_argument('--width-mm', type=float)
    parser.add_argument('--height-mm', type=float)
    parser.add_argument('--calibration', default='config/rgb-1280x720.json')
    parser.add_argument('--stale-seconds', type=float, default=1.5)
    parser.add_argument('--seconds', type=float, default=60, help='Duration in seconds; 0 runs continuously until stopped')
    parser.add_argument('--require-depth', action='store_true')
    parser.add_argument('--all-rgb', action='store_true', help='Offline audit of every recorded RGB, depth when exactly paired')
    parser.add_argument('--bag', help='Process a rosbag2 sqlite directory offline')
    parser.add_argument('--replay', action='store_true', help='Live DDS replay with recorded timestamps')
    parser.add_argument('--label')
    parser.add_argument('--mask', nargs=2, type=float, help='Controlled image masking interval in bag seconds')
    args = parser.parse_args()
    if args.aruco_id is not None:
        if (args.board or not 0 <= args.aruco_id < 1024 or not args.width_mm
                or not math.isfinite(args.width_mm) or args.width_mm != args.height_mm):
            parser.error('ArUco requires ID 0..1023 and equal positive width/height in mm')
    if args.board and (min(args.board) < 3 or not args.square_mm or args.square_mm <= 0):
        parser.error('Provide board inner corners and positive square side')
    if (args.width_mm is None) != (args.height_mm is None):
        parser.error('Provide both marker dimensions')
    if args.width_mm is not None and min(args.width_mm, args.height_mm) <= 0:
        parser.error('Marker dimensions must be positive')
    if args.mask and (not args.bag or args.mask[0] < 0 or args.mask[1] <= args.mask[0]):
        parser.error('Mask requires a bag and an increasing nonnegative interval')
    if args.stale_seconds <= 0:
        parser.error('Stale timeout must be positive')
    if args.seconds < 0 or not math.isfinite(args.seconds):
        parser.error('Duration must be finite and nonnegative; 0 means continuous')
    cv2.setNumThreads(1)
    if not 0 < args.confidence <= 1:
        parser.error('invalid confidence')
    data = Path(args.calibration).read_bytes()
    args.intrinsics_sha256 = hashlib.sha256(data).hexdigest()
    calibration = json.loads(data)
    estimator = TargetEstimator(calibration, args.board, args.square_mm,
                                (args.width_mm, args.height_mm) if args.width_mm else None, confidence=args.confidence, aruco_id=args.aruco_id)
    recorder = Recorder(args, calibration)
    diagnostics = {}
    try:
        if args.bag:
            diagnostics = offline_rgb(args, estimator, recorder) if args.all_rgb else offline(args, estimator, recorder)
        else:
            diagnostics = live(args, estimator, recorder)
    finally:
        recorder.close(diagnostics)
    if not recorder.counts:
        raise SystemExit('No frames processed. Check camera topics, domain and synchronized depth.')


if __name__ == '__main__':
    main()
