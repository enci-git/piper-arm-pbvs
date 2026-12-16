"""Generate reproducible labelled views of the rendered marker geometry."""
from pathlib import Path

import cv2
import numpy as np

from scene import POINTS

SIZE = 192
OUTLINE = np.array([[-.072, -.056, 0], [.072, -.056, 0],
                    [.072, .056, 0], [-.072, .056, 0]])
# Palette sampled from the rendered Gazebo target, in BGR order.
COLORS = [(55, 57, 255), (86, 255, 78), (255, 138, 75), (42, 255, 255)]
K = np.array([[155., 0, 96.], [0, 155., 96.], [0, 0, 1.]])


def frame(rng, i):
    sky = rng.normal([161, 148, 140], [16, 14, 14]).clip(0, 255)
    ground = np.repeat(rng.uniform(125, 196), 3)
    image = np.tile(sky.astype(np.uint8), (SIZE, SIZE, 1))
    horizon = rng.integers(63, 155)
    image[horizon:] = ground
    for _ in range(rng.integers(0, 6)):
        poly = rng.integers(0, SIZE, (3, 2), dtype=np.int32)
        color = rng.uniform(80, 200)
        cv2.fillConvexPoly(image, poly, (color, color, color))
    if i % 19 == 0:
        return image, ""
    rvec = rng.uniform([-.34, -.34, -.32], [.34, .34, .32])
    tvec = rng.uniform([-.105, -.068, .255], [.105, .068, .39])
    if i % 4 == 0:
        rvec *= .25
        tvec[:2] *= .35

    def project(points):
        xy, _ = cv2.projectPoints(points, rvec, tvec, K, None)
        return xy.reshape(-1, 2)

    outline = project(OUTLINE)
    corners = project(POINTS)
    if np.any(outline < 1) or np.any(outline > SIZE - 2):
        return frame(rng, i)
    brightness = rng.uniform(.74, 1.13)

    def paint(points, color):
        cv2.fillConvexPoly(image, np.round(points).astype(np.int32),
                           tuple((np.asarray(color) * brightness).clip(0, 255)), cv2.LINE_AA)

    paint(outline, [56, 46, 40])
    tile = np.array([[-.010, -.010, 0], [.010, -.010, 0],
                     [.010, .010, 0], [-.010, .010, 0]])
    for corner, color in zip(POINTS, COLORS):
        paint(project(tile + corner), color)

    if rng.random() < .25:
        image = cv2.GaussianBlur(image, (3, 3), 0)
    if rng.random() < .5:
        noise = rng.normal(0, rng.uniform(.5, 4), (SIZE, SIZE, 1))
        image = (image + noise).clip(0, 255).astype(np.uint8)
    low = outline.min(axis=0)
    high = outline.max(axis=0)
    annotation = [0, *((high + low) / 2 / SIZE), *((high - low) / SIZE)]
    for x, y in corners / SIZE:
        annotation.extend((x, y, 2))
    return image, " ".join(f"{x:.6f}" for x in annotation)


def main():
    root = Path("dataset").resolve()
    for split, n, seed in [("train", 192, 413), ("val", 40, 721)]:
        images = root / "images" / split
        labels = root / "labels" / split
        images.mkdir(parents=True, exist_ok=True)
        labels.mkdir(parents=True, exist_ok=True)
        rng = np.random.default_rng(seed)
        for i in range(n):
            image, label = frame(rng, i)
            cv2.imwrite(str(images / f"{i:04d}.png"), image)
            (labels / f"{i:04d}.txt").write_text(label + "\n" if label else "")
    (root / "data.yaml").write_text(
        f"path: {root}\ntrain: images/train\nval: images/val\n"
        "kpt_shape: [4, 3]\nflip_idx: [0, 1, 2, 3]\nnames: {0: target}\n")


if __name__ == "__main__":
    main()
