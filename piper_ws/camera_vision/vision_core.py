"""Shared pose estimation and validity state for live and recorded D435 images."""
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


class TargetEstimator:
    def __init__(self, calibration, board, square_mm, marker_size=None, confidence=.25, aruco_id=None):
        self.calibration = calibration
        self.K = np.asarray(calibration['k'], dtype=float).reshape(3, 3)
        self.D = np.asarray(calibration['d'], dtype=float)
        self.board = tuple(board) if board else None
        self.aruco_id = aruco_id
        self.detector = None
        self.weights_digest = None
        self.previous_corners = None
        if board:
            self.points = np.zeros((board[0] * board[1], 3))
            self.points[:, :2] = np.mgrid[0:board[0], 0:board[1]].T.reshape(-1, 2) * square_mm / 1000
            self.points[:, :2] -= self.points[:, :2].mean(axis=0)
        else:
            from pathlib import Path
            import board_pose
            from detector import Detector
            self.geometry = board_pose
            self.last_rotation = None
            self.last_stamp = None
            import os
            import hashlib
            root = os.environ.get('PIPER_VISION_ROOT')
            if aruco_id is not None:
                dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
                params = cv2.aruco.DetectorParameters()
                params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
                self.detector = cv2.aruco.ArucoDetector(dictionary, params)
            else:
                model = (Path(root) if root else Path(__file__).resolve().parents[1] /
                         'pbvs_sim/runs/target_pretrained/weights') / 'best.onnx'
                self.weights_digest = hashlib.sha256(model.read_bytes()).hexdigest()
                self.detector = Detector(str(model), confidence)
            self.points = None
            if marker_size:
                w, h = marker_size
                self.points = np.array([[-w, -h, 0], [w, -h, 0], [w, h, 0], [-w, h, 0]]) / 2000

    def corners(self, image):
        if self.board:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            small = cv2.resize(gray, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
            found, points = cv2.findChessboardCornersSB(small, self.board, cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not found:
                return None, ''
            points = (points * 2).astype(np.float32)
            cv2.cornerSubPix(gray, points, (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
            points = points.reshape(-1, 2).astype(float)
            # A symmetric board may reverse its indexing between frames.
            if self.previous_corners is not None:
                forward = np.linalg.norm(points - self.previous_corners)
                backward = np.linalg.norm(points[::-1] - self.previous_corners)
                if backward < forward:
                    points = points[::-1].copy()
            self.previous_corners = points.copy()
            return points, ''
        if self.aruco_id is not None:
            corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
            matches = [] if ids is None else np.flatnonzero(ids.ravel() == self.aruco_id)
            if len(matches) != 1:
                return None, ''
            # Decoded TL,TR,BR,BL correspond to the planner's x-right,y-down plane.
            return corners[matches[0]].reshape(4, 2).astype(float), ''
        detection = self.detector.predict(image)
        if detection is None:
            return None, ''
        return self.geometry.refine_corners(image, detection, printed=True), detection.confidence

    def measure(self, image, depth=None, encoding='', sync_dt_ms=None, driver=None, stamp=None):
        started = time.monotonic()
        if (image.shape[1], image.shape[0]) != (self.calibration['width'], self.calibration['height']):
            raise ValueError('Image size does not match the supplied calibration')
        result = dict(status='no_detection', confidence='', depth_status='no_pair',
                      sync_dt_ms=sync_dt_ms if sync_dt_ms is not None else '')
        if not self.board:
            stamp = started if stamp is None else stamp
            if self.last_stamp is None or not 0 < stamp - self.last_stamp <= .15:
                self.last_rotation = None
        points, confidence = self.corners(image)
        result['confidence'] = confidence
        if points is None:
            if not self.board:
                self.last_rotation = None
                if confidence != '':
                    result['status'] = 'corner_refinement'
            result['processing_ms'] = (time.monotonic() - started) * 1000
            return result, image
        preview = image.copy()
        if self.aruco_id is not None:
            cv2.aruco.drawDetectedMarkers(preview, [points.astype(np.float32).reshape(1,4,2)],
                                          np.array([[self.aruco_id]], np.int32))
        for x, y in np.round(points).astype(int):
            cv2.circle(preview, (x, y), 2, (0, 255, 255), 1)
        if self.points is None:
            result['status'] = 'dimensions_required'
            return result, preview
        result['status'] = 'pnp_rejected'
        try:
            if self.board:
                ok, rvec, tvec = cv2.solvePnP(self.points, points, self.K, self.D)
                if not ok or tvec[2, 0] <= 0:
                    return result, preview
                projected, _ = cv2.projectPoints(self.points, rvec, tvec, self.K, self.D)
                error = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - points) ** 2, axis=1)))
                result['reprojection_px'] = float(error)
            else:
                previous, self.last_rotation = self.last_rotation, None
                pose = self.geometry.estimate_pose(points, self.K, self.D, previous, self.points,
                                                   diagnostics=result)
                if pose is None:
                    return result, preview
                xyz, rotation, error = pose
                result['reprojection_px'] = float(error)
                tvec = xyz.reshape(3, 1)
                rvec = rotation.as_rotvec().reshape(3, 1)
        except cv2.error:
            return result, preview
        if not np.isfinite(error) or error >= 3:
            return result, preview
        if not self.board:
            self.last_rotation, self.last_stamp = rotation, stamp
        result['status'] = 'valid'
        result.update(zip(('x_m', 'y_m', 'z_m'), tvec.ravel().tolist()))
        rotation = Rotation.from_rotvec(rvec.ravel())
        result.update(zip(('qx', 'qy', 'qz', 'qw'), rotation.as_quat().tolist()))
        result.update(zip(('rx_deg', 'ry_deg', 'rz_deg'), rotation.as_euler('xyz', degrees=True).tolist()))
        cv2.drawFrameAxes(preview, self.K, self.D, rvec, tvec, .03)
        if driver and driver.get('model') in ('plumb_bob', 'rational_polynomial'):
            dk = np.asarray(driver['k']).reshape(3, 3)
            ok_driver, _, td = cv2.solvePnP(self.points, points, dk, np.asarray(driver['d']))
            if ok_driver:
                result['driver_pnp_z_m'] = float(td[2, 0])
        if depth is not None:
            result['depth_status'] = 'unsupported_encoding'
            if encoding in ('16UC1', '32FC1'):
                result['depth_status'] = 'shape_mismatch'
                if depth.shape == image.shape[:2]:
                    x, y = np.round(points.mean(axis=0)).astype(int)
                    result['depth_status'] = 'out_of_bounds'
                    if 3 <= x < depth.shape[1] - 3 and 3 <= y < depth.shape[0] - 3:
                        patch = depth[y-3:y+4, x-3:x+4]
                        values = patch[np.isfinite(patch) & (patch > 0)]
                        result['depth_status'] = 'invalid_depth'
                        if len(values) >= 10:
                            measured = float(np.median(values)) * (.001 if encoding == '16UC1' else 1.)
                            ray = np.r_[cv2.undistortPoints(np.array([[[x, y]]], dtype=float), self.K, self.D).reshape(2), 1.]
                            normal = rotation.as_matrix()[:, 2]
                            denominator = normal @ ray
                            if abs(denominator) > 1e-6:
                                expected = float(normal @ tvec.ravel() / denominator)
                                result.update(depth_status='valid', depth_m=measured,
                                              pnp_depth_at_sample_m=expected,
                                              depth_minus_pnp_mm=(measured - expected) * 1000)
        result['processing_ms'] = (time.monotonic() - started) * 1000
        return result, preview


class ObservationState:
    def __init__(self, timeout=.75):
        self.timeout = timeout
        self.state = 'LOST'
        self.streak = 0
        self.last_valid = None

    def update(self, now, valid=None):
        if self.last_valid is not None and now - self.last_valid > self.timeout:
            self.streak = 0
            self.state = 'LOST'
        if valid is False:
            self.streak = 0
            self.state = 'LOST'
        elif valid is True:
            self.last_valid = now
            self.streak += 1
            self.state = 'TRACKING' if self.streak >= 2 else 'REACQUIRING'
        return self.state
