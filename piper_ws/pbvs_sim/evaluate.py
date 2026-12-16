"""Score recorded PBVS and Gazebo truth without supplying feedback to the controller."""
import argparse
import csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scene import DISTANCE, TCP_STANDOFF, OPTICAL_ROTATION


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def vector(row, cols):
    return [float(row[c]) for c in cols.split()]


def rate(rows, key):
    return (len(rows) - 1) / max(1e-9, float(rows[-1][key]) - float(rows[0][key])) if len(rows) > 1 else 0.


def print_distribution(label, vals):
    vals = np.asarray(vals)
    print(f"  {label}: median {np.median(vals):.2f}, p95 {np.percentile(vals, 95):.2f}, max {max(vals):.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("servo")
    parser.add_argument("truth")
    args = parser.parse_args()
    trials = read(args.servo)
    tcp_mode = bool(trials and "tcp_x" in trials[0])
    distance = TCP_STANDOFF if tcp_mode else DISTANCE
    target_to_tcp = Rotation.identity()
    if tcp_mode:
        import xml.etree.ElementTree as ET
        root = ET.parse(Path(__file__).with_name("piper_camera.urdf")).getroot()
        rpy = np.fromstring(root.find("joint[@name='pbvs_camera_mount']/origin").get("rpy"), sep=" ")
        target_to_tcp = (Rotation.from_euler("xyz", rpy) * OPTICAL_ROTATION).inv()
    truth = read(args.truth)
    timestamps = np.asarray([float(r["sim"]) for r in truth])
    if not trials or not len(timestamps):
        parser.exit(1, "No matched records\n")
    def nearest(sim):
        i = int(np.clip(np.searchsorted(timestamps, sim), 0, len(timestamps) - 1))
        if i and abs(timestamps[i - 1] - sim) < abs(timestamps[i] - sim):
            i -= 1
        return truth[i] if abs(timestamps[i] - sim) <= .12 else None

    control_path = Path(args.servo).with_suffix(".control.csv")
    controls = read(control_path) if control_path.exists() else []
    for phase in ("initial", "static_offset", "moving", "hidden", "reappeared"):
        stats = []
        hold_samples = []
        tracks = []
        count = 0
        for row in trials:
            sim = float(row["sim"])
            actual = nearest(sim)
            if actual is None or actual["phase"] != phase:
                continue
            count += 1
            if row["detected"] != "1":
                if phase == "hidden" and row.get("tcp_x" if tcp_mode else "cam_x"):
                    hold_samples.append((sim, np.array(vector(row, "tcp_x tcp_y tcp_z" if tcp_mode else "cam_x cam_y cam_z"))))
                continue
            target = np.array(vector(actual, "x y z"))
            rotation = Rotation.from_quat(vector(actual, "qx qy qz qw"))
            cam = np.array(vector(row, "tcp_x tcp_y tcp_z" if tcp_mode else "cam_x cam_y cam_z"))
            cam_r = Rotation.from_quat(vector(row, "qx qy qz qw" if tcp_mode else "cx cy cz cw"))
            estimate = np.array(vector(row, "target_x target_y target_z"))
            est_r = Rotation.from_quat(vector(row, "tx ty tz tw"))
            cam_truth = nearest(float(row.get("camera_sim") or sim))
            if cam_truth is None or cam_truth["phase"] != phase:
                continue
            cam_target = np.array(vector(cam_truth, "x y z"))
            cam_target_rot = Rotation.from_quat(vector(cam_truth, "qx qy qz qw"))
            goal = cam_target - cam_target_rot.apply([0, 0, distance])
            tracks.append((cam[1], goal[1]))
            stats.append((row, 1000 * np.linalg.norm(estimate - target),
                          np.degrees((est_r.inv() * rotation).magnitude()),
                          1000 * np.linalg.norm(cam - goal),
                          np.degrees((cam_r.inv() * cam_target_rot * target_to_tcp).magnitude())))
        ticks = [(r, actual) for r in controls
                 if (actual := nearest(float(r["sim"]))) and actual["phase"] == phase]
        print(f"{phase}: {len(stats)}/{count} visual poses")
        if len(hold_samples) >= 2:
            end = hold_samples[-1][0]
            tail = np.array([p for t, p in hold_samples if end - t <= 1.])
            if len(tail) >= 2:
                displacement = np.linalg.norm(tail[:, None] - tail[None, :], axis=-1)
                print(f"  Controlled frame max displacement during last hidden sim second: {1000 * displacement.max():.2f} mm")
        if ticks and phase == "moving":
            # Score every control tick, even when vision drops or publication stops.
            errors = []
            for tick, actual in ticks:
                rot = Rotation.from_quat(vector(actual, "qx qy qz qw"))
                goal = vector(actual, "x y z") - rot.apply([0, 0, distance])
                errors.append(1000 * np.linalg.norm(vector(tick, "tcp_x tcp_y tcp_z") - goal))
            print_distribution("All control ticks position mm", errors)
            print(f"  Mean: {np.mean(errors):.2f} mm, below 5 mm: "
                  f"{np.mean(np.array(errors) < 5):.2%} of {len(errors)} ticks")
        if not stats:
            continue
        rows, pnp, pnp_angle, position, angle = zip(*stats)
        command_rows = [r for r, _ in ticks] if controls else rows
        transmitted = [r for r in command_rows if r["commanded"] == "1"]
        print(f"  Commands: {len(transmitted)}, {rate(transmitted, 'wall'):.2f} wall Hz, "
              f"{rate(transmitted, 'sim'):.2f} sim Hz")
        print_distribution("PnP position error mm", pnp)
        print_distribution("PnP angle error deg", pnp_angle)
        print_distribution("Controlled frame position error mm", position)
        print_distribution("Controlled frame angle error deg", angle)
        if phase == "moving":
            print(f"  Below 5 mm on matched visual frames: {np.mean(np.array(position) < 5):.2%}")
        if phase == "moving" and len(tracks) > 5:
            path = np.asarray(tracks)
            print(f"  Controlled frame Y excursion: {1000 * np.ptp(path[:, 0]):.1f} mm, "
                  f"target-induced reference excursion: {1000 * np.ptp(path[:, 1]):.1f} mm, "
                  f"zero-lag correlation: {np.corrcoef(path.T)[0, 1]:.2f}")
        if phase in ("static_offset", "reappeared"):
            phase_end = max(float(r["sim"]) for r in truth if r["phase"] == phase)
            settled = [(row, pos, rot) for row, _, _, pos, rot in stats
                       if float(row["sim"]) >= phase_end - 1.]
            if settled:
                print(f"  Last 1 sim second medians: {np.median([s[1] for s in settled]):.2f} mm, "
                      f"{np.median([s[2] for s in settled]):.2f} deg")
            first_phase = next(float(r["sim"]) for r in truth if r["phase"] == phase)
            for i, (row, _, _, pos, rot) in enumerate(stats):
                stamp = float(row["sim"])
                window = [v for v in stats[i:] if float(v[0]["sim"]) <= stamp + .55]
                if (len(window) > 1 and float(window[-1][0]["sim"]) - stamp >= .45
                        and all(v[3] < 5 and v[4] < 5 for v in window)
                        and np.max(np.diff([float(v[0]["sim"]) for v in window])) < .2):
                    print(f"  First 0.5 s within 5 mm / 5 deg: {stamp - first_phase:.2f} sim s")
                    break
            else:
                print("  No sustained interval within 5 mm / 5 deg")
        if phase == "reappeared":
            first = next(r for r in truth if r["phase"] == phase)
            print(f"  First pose: {float(rows[0]['wall']) - float(first['wall']):.2f} wall s")
            if transmitted:
                print(f"  Motion resumed: {float(transmitted[0]['wall']) - float(first['wall']):.2f} wall s")


if __name__ == "__main__":
    main()
