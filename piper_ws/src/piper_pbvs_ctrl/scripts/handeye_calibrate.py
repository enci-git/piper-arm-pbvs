#!/usr/bin/env python3
"""Read-only ROS image/flange sampling and offline eye-in-hand calibration.

Never sends motion commands or overwrites production calibration. Keep the board
fixed; move the arm using the pendant, stop, then press Enter to save a sample.
"""
import argparse
import json
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def transform(xyz, xyzw):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    t[:3, 3] = xyz
    return t


def object_points():
    p = np.zeros((88, 3), np.float64)
    p[:, :2] = np.mgrid[:11, :8].T.reshape(-1, 2) * .015
    return p


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def capture(folder, once=False):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from tf2_ros import Buffer, TransformListener
    from cv_bridge import CvBridge
    import select
    import sys

    folder.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('handeye_sample_readonly')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    bridge = CvBridge()
    latest = {}
    subscriptions = []
    for topic, cls, key in [('/camera/color/image_raw', Image, 'image'),
                            ('/camera/color/camera_info', CameraInfo, 'info')]:
        subscriptions.append(node.create_subscription(
            cls, topic, lambda m, k=key: latest.update({k: m}), qos_profile_sensor_data))
    history = deque(maxlen=80)
    pending = once
    last_attempt_stamp = None
    started = time.monotonic()
    print('保持标定板固定；用示教器改变机械臂姿态，停止后按 Enter 保存，q 退出。', flush=True)
    try:
        while rclpy.ok():
            if once and time.monotonic()-started > 20:
                raise RuntimeError('20 秒内没有获得合格的静止同步样本')
            rclpy.spin_once(node, timeout_sec=.05)
            try:
                tf = buffer.lookup_transform('base_link', 'flange', rclpy.time.Time())
                p, q = tf.transform.translation, tf.transform.rotation
                t = transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
                if not history or stamp(tf) != history[-1][0]:
                    history.append((stamp(tf), t))
            except Exception:
                tf = None
            if not once and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line or line.strip().lower() == 'q':
                    break
                pending = True
            if not pending:
                continue
            if not all(k in latest for k in ('image', 'info')) or tf is None:
                if time.monotonic() - started > 15:
                    raise RuntimeError('相机图像、CameraInfo 或 base_link->flange TF 不可用')
                continue
            image, info = latest['image'], latest['info']
            if once and stamp(image) == last_attempt_stamp:
                if time.monotonic()-started > 20:
                    raise RuntimeError('20 秒内没有获得可采集的新图像')
                continue
            recent = [(s, a) for s, a in history if stamp(tf)-s <= 1.2]
            if len(recent) < 5 or recent[-1][0]-recent[0][0] < .8:
                continue
            try:
                last_attempt_stamp = stamp(image)
                if abs(time.time()-stamp(image)) > 1 or recent[0][0] > stamp(image):
                    raise ValueError('图像已过期或静止窗口未覆盖图像时刻')
                try:
                    matched = buffer.lookup_transform('base_link', 'flange', rclpy.time.Time.from_msg(image.header.stamp))
                except Exception as e:
                    raise ValueError('图像时刻的法兰 TF 尚不可用') from e
                mp, mq = matched.transform.translation, matched.transform.rotation
                t = transform([mp.x, mp.y, mp.z], [mq.x, mq.y, mq.z, mq.w])
                if image.header.frame_id != info.header.frame_id or (image.width, image.height) != (info.width, info.height):
                    raise ValueError('图像与内参的坐标系或分辨率不一致')
                if info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                    raise ValueError('不支持的相机畸变模型')
                if max(np.linalg.norm(a[:3, 3]-t[:3, 3]) for _, a in recent) > .0005 or max(
                        Rotation.from_matrix(a[:3, :3].T@t[:3, :3]).magnitude() for _, a in recent) > np.deg2rad(.2):
                    raise ValueError('机械臂尚未稳定，请停稳约 1 秒再采集')
                im = bridge.imgmsg_to_cv2(image, 'bgr8')
                gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
                ok, corners = cv2.findChessboardCorners(gray, (11, 8))
                if not ok:
                    raise ValueError('未找到完整的 11x8 内角点，请调整姿态')
                corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                          (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER, 30, .001))
                previous = sorted(folder.glob('sample_*.json'))
                for old in previous:
                    a = np.array(json.loads(old.read_text())['base_from_flange'])
                    if np.linalg.norm(a[:3, 3]-t[:3, 3]) < .01 and Rotation.from_matrix(a[:3, :3].T@t[:3, :3]).magnitude() < np.deg2rad(5):
                        raise ValueError('姿态与已有样本过近，请改变位置和倾角')
                number = max([int(p.stem.split('_')[1]) for p in previous], default=0)+1
                stem = f'sample_{number:03d}'
                record = dict(image_stamp=stamp(image), tf_stamp=stamp(matched), base_frame='base_link',
                              end_frame='flange', camera_frame=image.header.frame_id,
                              base_from_flange=t.tolist(), k=list(info.k), d=list(info.d),
                              size=[image.width, image.height], inner_corners=[11, 8], square_m=.015,
                              corners=corners.reshape(-1, 2).tolist(), image=stem+'.png')
                if not cv2.imwrite(str(folder/(stem+'.png')), im):
                    raise RuntimeError('图像保存失败')
                (folder/(stem+'.json')).write_text(json.dumps(record, indent=2))
                print(f'已保存 {stem}，共 {len(previous)+1} 组。', flush=True)
                if once:
                    return
            except ValueError as e:
                print(f'未保存：{e}', flush=True)
                if once:
                    if time.monotonic()-started > 20:
                        raise
                    continue
            pending = False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def solve(folder):
    files = sorted(folder.glob('sample_*.json'))
    if len(files) < 15:
        raise ValueError(f'当前只有 {len(files)} 组；本流程要求至少 15 组，并留出最后 3 组验证')
    records = [json.loads(p.read_text()) for p in files]
    a, b, reprojection = [], [], []
    for p, s in zip(files, records):
        if s['inner_corners'] != [11, 8] or s['square_m'] != .015:
            raise ValueError(f'{p}: 棋盘格规格不一致')
        k, d = np.array(s['k']).reshape(3, 3), np.array(s['d'])
        corners = np.array(s['corners']).reshape(-1, 1, 2)
        ok, r, t = cv2.solvePnP(object_points(), corners, k, d)
        if not ok or t[2, 0] <= 0:
            raise ValueError(f'{p}: PnP 失败')
        uv = cv2.projectPoints(object_points(), r, t, k, d)[0]
        err = float(np.sqrt(np.mean(np.sum((uv-corners)**2, axis=2))))
        if err > 1:
            raise ValueError(f'{p}: 重投影 RMS {err:.3f}px 超过本流程 1px 检查阈值')
        reprojection.append(err)
        a.append(np.array(s['base_from_flange']))
        b.append(transform(t.ravel(), Rotation.from_rotvec(r.ravel()).as_quat()))
    n = len(a)-3
    rotations = np.array([Rotation.from_matrix(a[0][:3, :3].T@v[:3, :3]).as_rotvec() for v in a[1:n]])
    sv = np.linalg.svd(rotations, compute_uv=False)
    if sv[0] < np.deg2rad(15) or sv[1] < .15*sv[0]:
        raise ValueError('采样旋转变化不足：需要绕不同轴的倾斜姿态，不能仅平移或只绕同一轴转动')
    results = []
    for name, method in [('TSAI', cv2.CALIB_HAND_EYE_TSAI), ('PARK', cv2.CALIB_HAND_EYE_PARK), ('HORAUD', cv2.CALIB_HAND_EYE_HORAUD)]:
        r, t = cv2.calibrateHandEye([v[:3, :3] for v in a[:n]], [v[:3, 3] for v in a[:n]],
                                  [v[:3, :3] for v in b[:n]], [v[:3, 3] for v in b[:n]], method=method)
        if not np.isfinite(r).all() or not np.isfinite(t).all():
            continue
        x = np.eye(4); x[:3, :3] = r; x[:3, 3] = t.ravel()
        board = [u@x@v for u, v in zip(a, b)]
        center = np.mean([v[:3, 3] for v in board[:n]], axis=0)
        orientation = Rotation.from_matrix(np.array([v[:3, :3] for v in board[:n]])).mean()
        errors = [float(np.linalg.norm(v[:3, 3]-center)*1000) for v in board]
        angles = [float(np.rad2deg((orientation.inv()*Rotation.from_matrix(v[:3, :3])).magnitude())) for v in board]
        results.append(dict(method=name, xyz_m=t.ravel().tolist(), rpy_rad=Rotation.from_matrix(r).as_euler('xyz').tolist(),
                            flange_from_camera=x.tolist(), board_position_errors_mm=errors,
                            board_rotation_errors_deg=angles, train_rms_mm=float(np.sqrt(np.mean(np.square(errors[:n])))),
                            validation_rms_mm=float(np.sqrt(np.mean(np.square(errors[n:]))))))
    if not results:
        raise ValueError('所有求解方法均失败')
    report = dict(status='candidate_only_not_applied', train_samples=n, validation_samples=3,
                  files=[p.name for p in files], reprojection_rms_px=reprojection,
                  rotation_singular_values=sv.tolist(), solutions=results)
    (folder/'calibration_candidates.json').write_text(json.dumps(report, indent=2))
    for v in results:
        print(v['method'], 'xyz_m=', v['xyz_m'], '训练 RMS(mm)=', v['train_rms_mm'], '留出验证 RMS(mm)=', v['validation_rms_mm'])
    print('候选结果已保存；尚未修改 vision.yaml。需要审查残差并验证实物对准。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['capture', 'solve'])
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--once', action='store_true')
    args = parser.parse_args()
    if args.mode == 'capture':
        capture(args.dataset, args.once)
    else:
        solve(args.dataset)
