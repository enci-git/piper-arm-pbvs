"""Read historical PiPER logs and audit 4800bd8 interpolation. No ROS, SDK or bus."""
import json
import re
from pathlib import Path
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
CAPTURE = ROOT / 'piper_ws/runtime/field.Kd25JKgA/standby-check.json'


def audit(degrees, site):
    # Historical bridge lines 20, 22, 67-82. Exclude the starting measurement.
    factor = 57324.840764
    start = np.asarray(degrees) * 1000 / factor
    end = np.array([0., 1., -.95, 0., .65, 0.])
    blend = .5 * (1 - np.cos(np.pi * np.arange(1, 76)[:, None] / 75))
    requested = np.rint((start + blend * (end-start)) * factor) / 1000
    limits = site['limits']
    outside = ((requested < np.degrees(limits['lower'])) |
               (requested > np.degrees(limits['upper'])))
    return {'start_deg': list(degrees), 'outside_per_axis': outside.sum(0).tolist(),
            'outside_any': int(outside.any(1).sum()), 'total': len(requested),
            'final_inside': not bool(outside[-1].any())}


def outcomes(folder):
    for path in sorted(folder.glob('python3_*17975*.log')):
        text = path.read_text(errors='replace')
        for match in re.finditer(r'Lifting smoothly from (\[.*?\]) to (\[.*?\])\n[^\n]*?Ready joints=(\[.*?\]), mode=(\w+)', text):
            start, goal, actual = [np.array(json.loads(v)) for v in match.groups()[:3]]
            error = abs(goal-actual)
            yield dict(file=path.name, start_rad=start.tolist(), goal_rad=goal.tolist(),
                       measured_rad=actual.tolist(), mode=match[4],
                       worst_joint=int(error.argmax()+1),
                       max_error_deg=round(float(np.degrees(error.max())), 3))


if __name__ == '__main__':
    data = json.loads(CAPTURE.read_text())
    low, high = data['joint_deg_range']
    if low != high:
        raise ValueError('Cannot infer one joint pose from nonconstant ranges')
    site = yaml.safe_load(Path('/etc/piper-pbvs/site.yaml').read_text())
    edge = low.copy()
    edge[1:3] = [-3., 6.]
    print(json.dumps(dict(source=CAPTURE.name, samples=data['joint_samples'],
                          historical_start=audit(low, site), hypothetical_edge=audit(edge, site),
                          separate_logged_runs=list(outcomes(Path.home()/'.ros/log'))),indent=2))
