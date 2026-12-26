"""Describe recorded shadow TCP and goal positions, without changing site limits."""
import argparse
import json
import math
from pathlib import Path


def bounds(points, margin):
    axes = list(zip(*points))
    return ([math.floor(min(axis) * 1000) - margin for axis in axes],
            [math.ceil(max(axis) * 1000) + margin for axis in axes])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('status', type=Path, help='Full ROS topic echo of /pbvs/runtime/status')
    parser.add_argument('--margin-mm', type=int, default=10)
    args = parser.parse_args()
    if args.margin_mm < 0:
        parser.error('margin must be nonnegative')
    tcp, goals = [], []
    for line in args.status.read_text().splitlines():
        if not line.startswith('data: '):
            continue
        record = json.loads(line[6:].strip().strip("'"))
        if record.get('state') != 'SHADOW':
            continue
        for key, rows in [('tcp', tcp), ('target', goals)]:
            xyz = record[key][:3]
            if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
                parser.error(f'invalid {key}')
            rows.append(xyz)
    if not tcp:
        parser.error('no SHADOW samples')
    print(f'base_link / mm，{len(tcp)} 条影子记录，未验证路径或停车距离')
    print('首帧 TCP', [round(x * 1000, 2) for x in tcp[0]])
    print('TCP 范围', bounds(tcp, 0))
    print('悬停目标范围', bounds(goals, 0))
    print(f'合并后每侧外扩 {args.margin_mm} mm', bounds(tcp + goals, args.margin_mm))


if __name__ == '__main__':
    main()
