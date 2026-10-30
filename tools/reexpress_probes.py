#!/usr/bin/env python3
"""Express shared probes relative to the current taught target, for reuse after re-teaching.

Each probe JSON keeps the visual prior, the observed male poses (base frame) and the taught
attachment pose `aligned_attachment_pose` = [x, y, z, rotation vector]. Every pose is left-multiplied
by T_new T_old^-1 of the taught attachment poses, so all poses relative to the female are unchanged
and the prior again equals the current taught target times the bias, as the task node requires.

  python3 tools/reexpress_probes.py --source /path/to/probes --output /path/to/new_probes
  python3 tools/reexpress_probes.py --source ... --output ... --aligned-pose x y z rx ry rz
"""
import argparse
import json
import math
from pathlib import Path


def rotation(vector):
    angle = math.sqrt(sum(v * v for v in vector))
    if angle < 1e-15:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z = (v / angle for v in vector)
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [[t*x*x + c, t*x*y - s*z, t*x*z + s*y],
            [t*x*y + s*z, t*y*y + c, t*y*z - s*x],
            [t*x*z - s*y, t*y*z + s*x, t*z*z + c]]


def pose(values):
    r = rotation(values[3:6])
    return [r[0] + [values[0]], r[1] + [values[1]], r[2] + [values[2]], [0.0, 0.0, 0.0, 1.0]]


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inverse(t):
    r = [[t[j][i] for j in range(3)] for i in range(3)]
    p = [-sum(r[i][k] * t[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [p[0]], r[1] + [p[1]], r[2] + [p[2]], [0.0, 0.0, 0.0, 1.0]]


def from_row_major(values):
    return [list(values[4 * i:4 * i + 4]) for i in range(4)]


def row_major(matrix):
    return [value for row in matrix for value in row]


def configured_pose(interface):
    import yaml
    path = Path(__file__).resolve().parents[1] / 'src/space_assembly_bringup/config/interfaces' / interface / 'experiment.yaml'
    pose_config = yaml.safe_load(path.read_text())['benchmark']['aligned_attachment_pose']
    return list(pose_config['position']) + list(pose_config['orientation_rotation_vector'])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--aligned-pose', type=float, nargs=6, help='current taught attachment pose; default: experiment.yaml')
    parser.add_argument('--interface', default='lotus')
    args = parser.parse_args()
    target = args.aligned_pose or configured_pose(args.interface)
    args.output.mkdir(parents=True, exist_ok=False)
    for path in sorted(args.source.glob('*.json')):
        probe = json.loads(path.read_text())
        recorded = probe['aligned_attachment_pose']
        change = multiply(pose(target), inverse(pose(recorded)))
        probe['prior_row_major'] = row_major(multiply(change, from_row_major(probe['prior_row_major'])))
        probe['observations_row_major'] = [row_major(multiply(change, from_row_major(values)))
                                           for values in probe['observations_row_major']]
        probe['recorded_probe_datum'] = probe.get('recorded_probe_datum', recorded)
        probe['recorded_from'] = probe.get('recorded_from', str(path))
        probe['aligned_attachment_pose'] = list(target)
        (args.output / path.name).write_text(json.dumps(probe) + '\n')
        print(path.name)


if __name__ == '__main__':
    main()
