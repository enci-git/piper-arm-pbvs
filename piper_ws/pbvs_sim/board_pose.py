"""Four-colour board geometry shared by Gazebo and D435. No ROS dependencies."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation


# OpenCV hue ranges for printed red (wraps), green, blue, yellow.
PRINT_HUES = ((165, 12), (45, 95), (95, 135), (15, 43))


def printed_component(stats, centers, landmark, scale, crop_shape):
    """Score compact regions near a keypoint. Ignore edge fragments and tiny speckles."""
    x, y, w, h, area = stats.T
    height, width = crop_shape
    distance = np.linalg.norm(centers - landmark, axis=1)
    # Printed squares occupy roughly 2% of the squared long side of the board.
    expected = .02 * scale**2
    keep = ((area >= max(15, .12 * expected)) & (area <= 4 * expected)
            & (area >= .35 * w * h) & (distance <= max(15, .28 * scale))
            & (x > 0) & (y > 0) & (x+w < width) & (y+h < height))
    if not keep.any():
        return None
    indices = np.flatnonzero(keep)
    cost = distance[indices] / scale + .10 * np.abs(np.log(area[indices] / expected))
    return indices[np.argmin(cost)]


def refine_corners(image, detection, *, printed=False):
    """Find marker centers in the YOLO crop and associate them with its landmarks."""
    h, w = image.shape[:2]
    left, top, right, bottom = detection.box
    scale = max(right - left, bottom - top)
    if scale <= 0 or detection.corners.shape != (4, 2) or not np.isfinite(detection.corners).all():
        return None
    padding = max(12., (.12 if printed else .25) * scale)
    x0, x1 = max(0, int(left - padding)), min(w, int(right + padding) + 1)
    y0, y1 = max(0, int(top - padding)), min(h, int(bottom + padding) + 1)
    if x1 <= x0 or y1 <= y0:
        return None
    crop = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV).astype(np.int16)
    refined = []
    areas = []
    colors = PRINT_HUES if printed else (0, 60, 109, 30)
    for landmark, hue in zip(detection.corners, colors):
        if printed:
            lo, hi = hue
            h = crop[..., 0]
            band = ((h > lo) | (h < hi)) if lo > hi else ((h >= lo) & (h < hi))
            mask = band & (crop[..., 1] > 60) & (crop[..., 2] > 50)
        else:
            dh = np.abs(crop[..., 0] - hue)
            mask = (np.minimum(dh, 180 - dh) <= 15) & (crop[..., 1] > 100) & (crop[..., 2] > 80)
        _, _, stats, centers = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        if printed:
            index = printed_component(stats[1:], centers[1:] + [x0, y0], landmark, scale, mask.shape)
            if index is None:
                return None
            refined.append(centers[index+1] + [x0, y0])
            areas.append(stats[index+1, cv2.CC_STAT_AREA])
            continue
        candidates = centers[1:][stats[1:, cv2.CC_STAT_AREA] >= 12] + [x0, y0]
        if not len(candidates):
            return None
        nearest = candidates[np.argmin(np.linalg.norm(candidates - landmark, axis=1))]
        if np.linalg.norm(nearest - landmark) > max(40., .65 * max(right - left, bottom - top)):
            return None
        refined.append(nearest)
    points = np.array(refined, dtype=np.float64)
    if printed and (max(areas) > 4 * min(areas) or not cv2.isContourConvex(points.astype(np.float32))):
        return None
    return points


def estimate_pose(keypoints, camera_matrix, distortion, previous, model_points, *, diagnostics=None):
    if not cv2.isContourConvex(keypoints.astype(np.float32)) or abs(cv2.contourArea(keypoints.astype(np.float32))) < 150:
        return None
    found, rotations, translations, _ = cv2.solvePnPGeneric(
        model_points, keypoints, camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE)
    # IPPE may return two NaN solutions for a fronto-parallel board.
    if not found or not any(np.isfinite(r).all() and np.isfinite(t).all()
                            for r, t in zip(rotations, translations)):
        ok, r, t = cv2.solvePnP(model_points, keypoints, camera_matrix, distortion,
                                flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rotations, translations = (r,), (t,)
    solutions = []
    for rvec, tvec in zip(rotations, translations):
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rvec, tvec = cv2.solvePnPRefineLM(model_points, keypoints, camera_matrix, distortion, rvec, tvec)
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rotation = Rotation.from_rotvec(rvec.ravel())
        position = tvec.ravel()
        if np.any((rotation.apply(model_points) + position)[:, 2] <= 0):
            continue
        if rotation.apply([0, 0, 1])[2] < .35:
            continue
        projected, _ = cv2.projectPoints(model_points, rvec, tvec, camera_matrix, distortion)
        residual = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - keypoints) ** 2, axis=1)))
        if diagnostics is not None and np.isfinite(residual):
            diagnostics['reprojection_px'] = min(float(residual), diagnostics.get('reprojection_px', np.inf))
        if not np.isfinite(residual) or residual > 3.0:
            continue
        continuity = 0. if previous is None else .55 * (previous.inv() * rotation).magnitude()
        solutions.append((residual + continuity, position, rotation, residual))
    if not solutions:
        return None
    _, position, rotation, residual = min(solutions, key=lambda entry: entry[0])
    return position, rotation, residual
