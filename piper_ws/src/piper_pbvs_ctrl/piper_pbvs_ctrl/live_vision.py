"""Ultra-low-latency RGB-only visual pose node (up to 60 FPS) for ArUco & four-color board.

Subscribes directly to /camera/camera/color/image_raw and /camera/camera/color/camera_info
with BEST_EFFORT depth=1 QoS (always processes the freshest frame, zero depth sync stalls).
Uses the live CameraInfo intrinsics so 640x480x60, 848x480x60, and 1280x720x30 all work
seamlessly. Publishes /vision/target_pose_camera (+Z into target, X right, Y down).
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import time
from typing import Optional

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def _import_vision_modules():
    root = Path(
        os.environ.get(
            'PIPER_VISION_ROOT',
            Path(__file__).resolve().parents[4] / 'piper_ws' / 'runtime' / 'vision',
        )
    )
    if not root.is_dir():
        root = Path(__file__).resolve().parents[4] / 'piper_ws' / 'pbvs_sim'
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    import board_pose
    return root, board_pose


# Printed four-color board HSV hue ranges: Red (wraps), Green, Blue, Yellow
_LIVE_PRINT_HUES = ((162, 16), (40, 98), (92, 138), (14, 46))


def _predict_topk_yolo(yolo_detector, image: np.ndarray, top_k: int = 6):
    """Run YOLO ONNX inference and return up to top_k NMS-filtered Detection candidates.

    Prevents a high-scoring background false positive (e.g. a black office chair base)
    from masking the real four-color board in the same frame.
    """
    from detector import Detection

    if yolo_detector.infer is None:
        det = yolo_detector.predict(image)
        return [det] if det is not None else []

    h, w = image.shape[:2]
    scale = min(yolo_detector.height / h, yolo_detector.width / w)
    nw, nh = round(w * scale), round(h * scale)
    pad_x, pad_y = (yolo_detector.width - nw) // 2, (yolo_detector.height - nh) // 2
    resized = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((yolo_detector.height, yolo_detector.width, 3), 114, dtype=np.uint8)
    canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
    rgb = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
    output = yolo_detector.infer(rgb)[0]

    scores = output[4]
    keep = np.flatnonzero(scores >= yolo_detector.threshold)
    if not len(keep):
        return []
    order = keep[np.argsort(scores[keep])[::-1]]

    # Simple greedy NMS in pixel coordinates
    selected = []
    for idx in order:
        col = output[:, idx]
        box = np.r_[col[:2] - col[2:4] / 2.0, col[:2] + col[2:4] / 2.0]
        box = (box - [pad_x, pad_y, pad_x, pad_y]) / scale
        area_a = max(1.0, (box[2] - box[0]) * (box[3] - box[1]))
        overlaps = False
        for prev in selected:
            pb = prev.box
            ix0, iy0 = max(box[0], pb[0]), max(box[1], pb[1])
            ix1, iy1 = min(box[2], pb[2]), min(box[3], pb[3])
            if ix1 > ix0 and iy1 > iy0:
                inter = (ix1 - ix0) * (iy1 - iy0)
                area_b = max(1.0, (pb[2] - pb[0]) * (pb[3] - pb[1]))
                if inter / (area_a + area_b - inter) > 0.45:
                    overlaps = True
                    break
        if overlaps:
            continue
        corners = (col[5:].reshape(4, 3)[:, :2] - [pad_x, pad_y]) / scale
        selected.append(Detection(box, corners, float(col[4])))
        if len(selected) >= top_k:
            break
    return selected


def _refine_color_corners_live(bgr: np.ndarray, det, board_pose) -> tuple[Optional[np.ndarray], list[bool]]:
    """Verify all 4 printed R/G/B/Y patches exist in HSV + dark board interior.

    Rejects background false positives (chairs/monitors) that lack all 4 color squares.
    """
    refined = board_pose.refine_corners(bgr, det, printed=True)
    if refined is not None:
        return refined, [False, False, False, False]

    if det.corners.shape != (4, 2) or not np.isfinite(det.corners).all():
        return None, []

    h_img, w_img = bgr.shape[:2]
    left, top, right, bottom = det.box
    scale = float(max(right - left, bottom - top))
    if scale <= 0.0:
        return None, []

    pad = max(14.0, 0.16 * scale)
    x0, x1 = max(0, int(left - pad)), min(w_img, int(right + pad) + 1)
    y0, y1 = max(0, int(top - pad)), min(h_img, int(bottom + pad) + 1)
    if x1 <= x0 or y1 <= y0:
        return None, []

    crop = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV).astype(np.int16)
    expected = 0.02 * scale * scale
    pts = []
    areas_found = []

    for landmark, (lo_h, hi_h) in zip(det.corners, _LIVE_PRINT_HUES):
        hue = crop[..., 0]
        band = ((hue > lo_h) | (hue < hi_h)) if lo_h > hi_h else ((hue >= lo_h) & (hue < hi_h))
        mask = band & (crop[..., 1] > 45) & (crop[..., 2] > 40)
        n_labels, _, stats, centers = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        chosen = None
        chosen_area = 0.0
        if n_labels > 1:
            st = stats[1:]
            ct = centers[1:] + np.array([x0, y0], dtype=np.float64)
            areas = st[:, cv2.CC_STAT_AREA].astype(np.float64)
            ws = st[:, cv2.CC_STAT_WIDTH].astype(np.float64)
            hs = st[:, cv2.CC_STAT_HEIGHT].astype(np.float64)
            dists = np.linalg.norm(ct - landmark, axis=1)
            keep = (
                (areas >= max(12.0, 0.08 * expected))
                & (areas <= 5.0 * expected)
                & (areas >= 0.30 * ws * hs)
                & (dists <= max(16.0, 0.28 * scale))
            )
            if keep.any():
                idx = np.flatnonzero(keep)
                cost = dists[idx] / scale + 0.10 * np.abs(np.log(areas[idx] / max(expected, 1.0)))
                best_i = idx[int(np.argmin(cost))]
                chosen = ct[best_i]
                chosen_area = float(areas[best_i])
        if chosen is None:
            return None, []
        pts.append(chosen)
        areas_found.append(chosen_area)

    if max(areas_found) > 5.0 * min(areas_found):
        return None, []

    arr = np.array(pts, dtype=np.float64)
    arr32 = arr.astype(np.float32)
    if not cv2.isContourConvex(arr32) or abs(cv2.contourArea(arr32)) < 150.0:
        return None, []

    # Verify the center of the board is dark (black printed background)
    cx, cy = np.round(arr.mean(axis=0)).astype(int)
    r_patch = max(4, int(0.08 * scale))
    patch = bgr[max(0, cy - r_patch):min(h_img, cy + r_patch + 1),
                max(0, cx - r_patch):min(w_img, cx + r_patch + 1)]
    if patch.size > 0 and float(np.median(patch)) > 115.0:
        return None, []

    return arr, [False, False, False, False]


def _estimate_pose_live(
    keypoints: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    previous: Optional[Rotation],
    model_points: np.ndarray,
    max_reproj_px: float,
):
    """Planar IPPE+LM PnP with configurable reprojection threshold for live fallback."""
    pts32 = keypoints.astype(np.float32)
    if not cv2.isContourConvex(pts32) or abs(cv2.contourArea(pts32)) < 150.0:
        return None
    found, rotations, translations, _ = cv2.solvePnPGeneric(
        model_points, keypoints, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE
    )
    if not found or not any(
        np.isfinite(r).all() and np.isfinite(t).all()
        for r, t in zip(rotations, translations)
    ):
        ok, r, t = cv2.solvePnP(
            model_points, keypoints, camera_matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE
        )
        if not ok:
            return None
        rotations, translations = (r,), (t,)

    solutions = []
    for rvec, tvec in zip(rotations, translations):
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rvec, tvec = cv2.solvePnPRefineLM(
            model_points, keypoints, camera_matrix, distortion, rvec, tvec
        )
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rotation = Rotation.from_rotvec(rvec.ravel())
        position = tvec.ravel()
        if np.any((rotation.apply(model_points) + position)[:, 2] <= 0.0):
            continue
        if rotation.apply([0.0, 0.0, 1.0])[2] < 0.35:
            continue
        projected, _ = cv2.projectPoints(model_points, rvec, tvec, camera_matrix, distortion)
        residual = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - keypoints) ** 2, axis=1))))
        if not np.isfinite(residual) or residual > max_reproj_px:
            continue
        continuity = 0.0 if previous is None else 0.55 * (previous.inv() * rotation).magnitude()
        solutions.append((residual + continuity, position, rotation, residual))
    if not solutions:
        return None
    _, position, rotation, residual = min(solutions, key=lambda entry: entry[0])
    return position, rotation, residual


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='High-FPS RGB-only visual pose node for ArUco 582 or four-color board'
    )
    parser.add_argument('--target', choices=['aruco', 'color'], default='aruco')
    parser.add_argument('--aruco-id', type=int, default=582)
    parser.add_argument('--width-mm', type=float, default=None)
    parser.add_argument('--height-mm', type=float, default=None)
    parser.add_argument('--confidence', type=float, default=0.25)
    parser.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    parser.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    parser.add_argument('--pose-topic', default='/vision/target_pose_camera')
    parser.add_argument('--preview-topic', default='/vision/annotated_image')
    parser.add_argument('--show', action='store_true', help='Display live annotated OpenCV window')
    return parser


def main(argv: Optional[list[str]] = None) -> None:
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import CameraInfo, Image

    parser = build_arg_parser()
    args, ros_args = parser.parse_known_args(argv)
    if os.environ.get('ROS_DOMAIN_ID') is None:
        os.environ['ROS_DOMAIN_ID'] = '76'

    cv2.setNumThreads(1)
    vision_root, board_pose = _import_vision_modules()

    if args.target == 'aruco':
        w = args.width_mm if args.width_mm is not None else 50.0
        h = args.height_mm if args.height_mm is not None else 50.0
        if hasattr(cv2.aruco, 'getPredefinedDictionary'):
            aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
        else:
            aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_ARUCO_ORIGINAL)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            aruco_params = cv2.aruco.DetectorParameters()
            aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
        else:
            aruco_params = cv2.aruco.DetectorParameters_create()
            aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            aruco_detector = None
        yolo_detector = None
    else:
        w = args.width_mm if args.width_mm is not None else 114.0
        h = args.height_mm if args.height_mm is not None else 80.0
        from detector import Detector
        model_path = vision_root / 'best.onnx'
        if not model_path.is_file():
            model_path = Path(__file__).resolve().parents[4] / 'piper_ws/pbvs_sim/runs/target_pretrained/weights/best.onnx'
        yolo_detector = Detector(str(model_path), args.confidence)
        aruco_dict = aruco_params = aruco_detector = None

    # Board frame: TL, TR, BR, BL -> +X right, +Y down, +Z into board (matches camera optical frame)
    model_points = np.array(
        [[-w, -h, 0.0], [w, -h, 0.0], [w, h, 0.0], [-w, h, 0.0]],
        dtype=np.float64,
    ) / 2000.0

    rclpy.init(args=ros_args)

    class LiveRGBVisionNode(Node):
        def __init__(self) -> None:
            super().__init__('piper_live_rgb_vision')
            self.bridge = CvBridge()
            self.K: Optional[np.ndarray] = None
            self.D: Optional[np.ndarray] = None
            self._last_rot: Optional[Rotation] = None
            self._last_valid_t = 0.0
            self._last_preview_t = 0.0

            self._frames = 0
            self._valids = 0
            self._fallbacks = 0
            self._proc_sum = 0.0
            self._stat_t = time.monotonic()

            # Match camera publisher reliability; keep depth=1 so stale frames are dropped
            qos_info = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            qos_img = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            # Check if camera uses BEST_EFFORT
            pubs = self.get_publishers_info_by_topic(args.image_topic)
            if pubs and any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs):
                qos_img = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                )

            self._pub_pose = self.create_publisher(PoseStamped, args.pose_topic, 10)
            self._pub_preview = self.create_publisher(Image, args.preview_topic, 1)
            self.create_subscription(CameraInfo, args.info_topic, self._on_info, qos_info)
            self.create_subscription(Image, args.image_topic, self._on_image, qos_img)
            self.get_logger().info(
                f'LiveRGBVision started: target={args.target} ({w:.0f}x{h:.0f}mm'
                + (f', ID={args.aruco_id})' if args.target == 'aruco' else ')')
            )

        def _on_info(self, msg: CameraInfo) -> None:
            if self.K is None:
                self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
                self.D = np.array(msg.d, dtype=np.float64)
                self.get_logger().info(
                    f'Received CameraInfo {msg.width}x{msg.height}, '
                    f'fx={self.K[0,0]:.1f}, fy={self.K[1,1]:.1f}'
                )

        def _detect_corners(self, bgr: np.ndarray):
            if args.target == 'aruco':
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                if aruco_detector is not None:
                    corners, ids, _ = aruco_detector.detectMarkers(gray)
                else:
                    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)
                if ids is None:
                    return None, 3.0, None, []
                matches = np.flatnonzero(ids.ravel() == args.aruco_id)
                if len(matches) != 1:
                    return None, 2.2, None, []
                return corners[matches[0]].reshape(4, 2).astype(np.float64), 2.2, None, [False] * 4
            candidates = _predict_topk_yolo(yolo_detector, bgr, top_k=6)
            if not candidates:
                return None, 3.0, None, []
            for cand in candidates:
                pts, fb_flags = _refine_color_corners_live(bgr, cand, board_pose)
                if pts is not None:
                    return pts, 3.5, cand, fb_flags
            # None of the YOLO candidates had all 4 R/G/B/Y color squares (rejected false positive)
            return None, 3.0, None, []

        def _on_image(self, msg: Image) -> None:
            if self.K is None:
                return
            t_start = time.monotonic()
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self._frames += 1

            if t_start - self._last_valid_t > 0.25:
                self._last_rot = None

            pts, max_reproj, det, fb_flags = self._detect_corners(bgr)
            pose_res = None
            if pts is not None:
                try:
                    pose_res = _estimate_pose_live(
                        pts, self.K, self.D, self._last_rot, model_points, max_reproj
                    )
                except cv2.error:
                    pose_res = None

            if pose_res is not None:
                xyz, rot, reproj = pose_res
                if 0.08 <= xyz[2] <= 1.35 and reproj <= max_reproj:
                    self._last_rot = rot
                    self._last_valid_t = t_start
                    self._valids += 1
                    q = rot.as_quat()
                    out = PoseStamped()
                    out.header = msg.header
                    out.pose.position.x = float(xyz[0])
                    out.pose.position.y = float(xyz[1])
                    out.pose.position.z = float(xyz[2])
                    out.pose.orientation.x = float(q[0])
                    out.pose.orientation.y = float(q[1])
                    out.pose.orientation.z = float(q[2])
                    out.pose.orientation.w = float(q[3])
                    self._pub_pose.publish(out)

            self._proc_sum += (time.monotonic() - t_start) * 1000.0

            want_pub = self._pub_preview.get_subscription_count() > 0 and (t_start - self._last_preview_t) >= 0.033
            want_win = bool(args.show) and (t_start - self._last_preview_t) >= 0.033
            if want_pub or want_win:
                vis = bgr.copy()
                if det is not None:
                    x0, y0, x1, y1 = [int(round(v)) for v in det.box]
                    box_color = (0, 165, 255) if any(fb_flags) else (0, 220, 0)
                    cv2.rectangle(vis, (x0, y0), (x1, y1), box_color, 2)
                    cv2.putText(
                        vis, f'YOLO conf={det.confidence:.2f}', (x0, max(18, y0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1, cv2.LINE_AA,
                    )
                labels = ('R', 'G', 'B', 'Y') if args.target == 'color' else ('1', '2', '3', '4')
                if pts is not None:
                    for idx, (x, y) in enumerate(np.round(pts).astype(int)):
                        is_fb = idx < len(fb_flags) and fb_flags[idx]
                        color = (255, 0, 255) if is_fb else (0, 255, 255)
                        if is_fb:
                            cv2.drawMarker(vis, (x, y), color, cv2.MARKER_TILTED_CROSS, 10, 2)
                        else:
                            cv2.circle(vis, (x, y), 4, color, -1)
                        cv2.putText(
                            vis, f'{labels[idx]}' + ('*' if is_fb else ''), (x + 5, y - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA,
                        )
                    cv2.polylines(vis, [np.round(pts).astype(np.int32).reshape(-1, 1, 2)], True, (255, 255, 0), 1)
                if pose_res is not None:
                    xyz, rot, reproj = pose_res
                    cv2.drawFrameAxes(
                        vis, self.K, self.D,
                        rot.as_rotvec().reshape(3, 1),
                        xyz.reshape(3, 1), 0.04,
                    )
                    tag = 'FB' if any(fb_flags) else 'HSV'
                    cv2.putText(
                        vis,
                        f'OK[{tag}] XYZ(cm): {xyz[0]*100:+.1f},{xyz[1]*100:+.1f},{xyz[2]*100:.1f} reproj={reproj:.2f}px',
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 0), 2,
                    )
                else:
                    reason = 'NO YOLO' if (args.target == 'color' and det is None) else ('CORNER REJECT' if pts is None else 'PNP REJECT')
                    cv2.putText(
                        vis, f'LOST ({reason})', (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 120, 255), 2,
                    )
                cv2.putText(
                    vis, 'Cyan=HSV centroid  Magenta(*)=YOLO fallback', (10, vis.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1, cv2.LINE_AA,
                )
                if want_pub:
                    pmsg = self.bridge.cv2_to_imgmsg(vis, 'bgr8')
                    pmsg.header = msg.header
                    self._pub_preview.publish(pmsg)
                if want_win:
                    cv2.imshow('PiPER Live Vision (q to close)', vis)
                    cv2.waitKey(1)
                self._last_preview_t = t_start

            now = time.monotonic()
            if now - self._stat_t >= 2.0:
                dt_stat = now - self._stat_t
                fps = self._frames / dt_stat
                avg_ms = self._proc_sum / max(1, self._frames)
                fb_info = f', fb {self._fallbacks}' if self._fallbacks else ''
                self.get_logger().info(
                    f'vision: {fps:.1f} Hz (valid {self._valids}/{self._frames}{fb_info}, avg {avg_ms:.1f} ms)'
                )
                self._frames = 0
                self._valids = 0
                self._fallbacks = 0
                self._proc_sum = 0.0
                self._stat_t = now

    node = LiveRGBVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
