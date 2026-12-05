#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np


def quaternion_multiply(lhs, rhs):
    lw, lx, ly, lz = np.moveaxis(lhs, -1, 0)
    rw, rx, ry, rz = np.moveaxis(rhs, -1, 0)
    return np.stack((
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    ), axis=-1)


def quaternion_rotate(quaternion, vectors):
    quaternion = np.broadcast_to(quaternion, (len(vectors), 4))
    zeros = np.zeros((len(vectors), 1))
    vector_quaternions = np.column_stack((zeros, vectors))
    inverse = quaternion * np.array([1.0, -1.0, -1.0, -1.0])
    return quaternion_multiply(
        quaternion_multiply(quaternion, vector_quaternions), inverse)[:, 1:]


def load_pgo_poses(path):
    poses = np.loadtxt(path)
    if poses.ndim != 2 or poses.shape[1] != 9:
        raise ValueError(f'{path}: expected N x 9 PGO poses, got {poses.shape}')
    expected = np.arange(len(poses))
    if not np.array_equal(poses[:, 0], expected):
        raise ValueError(f'{path}: pose indices must be contiguous from zero')
    if not np.isfinite(poses).all():
        raise ValueError(f'{path}: poses contain non-finite values')
    return poses


def load_hba_poses(path):
    poses = np.loadtxt(path)
    if poses.ndim != 2 or poses.shape[1] != 7:
        raise ValueError(f'{path}: expected N x 7 HBA poses, got {poses.shape}')
    if not np.isfinite(poses).all():
        raise ValueError(f'{path}: poses contain non-finite values')
    return poses


def normalize_pgo_poses(source):
    xyz = source[:, 2:5]
    quaternion = source[:, 5:9].copy()
    norms = np.linalg.norm(quaternion, axis=1, keepdims=True)
    if np.any(norms <= 0):
        raise ValueError('PGO poses contain a zero quaternion')
    quaternion /= norms

    first_inverse = quaternion[0] * np.array([1.0, -1.0, -1.0, -1.0])
    normalized_xyz = quaternion_rotate(first_inverse, xyz - xyz[0])
    normalized_quaternion = quaternion_multiply(first_inverse, quaternion)
    normalized_quaternion /= np.linalg.norm(
        normalized_quaternion, axis=1, keepdims=True)
    return np.column_stack((normalized_xyz, normalized_quaternion))


def prepare(args):
    source = load_pgo_poses(args.source)
    normalized = normalize_pgo_poses(source)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(args.output, normalized, fmt='%.15g')
    if np.linalg.norm(normalized[0, :3]) > 1e-9:
        raise RuntimeError('failed to normalize first pose translation')
    print(f'prepared_poses={len(normalized)} output={args.output}')


def export(args):
    source = load_pgo_poses(args.source)
    hba = load_hba_poses(args.hba)
    if len(source) != len(hba):
        raise ValueError('PGO and HBA pose counts differ')

    first_translation = source[0, 2:5]
    first_quaternion = source[0, 5:9].copy()
    first_quaternion /= np.linalg.norm(first_quaternion)
    global_xyz = quaternion_rotate(first_quaternion, hba[:, :3]) + first_translation
    global_quaternion = quaternion_multiply(first_quaternion, hba[:, 3:7])
    global_quaternion /= np.linalg.norm(global_quaternion, axis=1, keepdims=True)
    exported = np.column_stack((
        source[:, :2], global_xyz, global_quaternion))
    np.savetxt(
        args.output, exported,
        fmt=['%d', '%.15g', '%.15g', '%.15g', '%.15g',
             '%.15g', '%.15g', '%.15g', '%.15g'])
    print(f'exported_poses={len(exported)} output={args.output}')


def nearby_revisit_pairs(xy, timestamps, radius, min_time):
    buckets = {}
    pairs = []
    radius_squared = radius * radius
    for index, point in enumerate(xy):
        cell = tuple(np.floor(point / radius).astype(int))
        for cell_x in range(cell[0] - 1, cell[0] + 2):
            for cell_y in range(cell[1] - 1, cell[1] + 2):
                for other in buckets.get((cell_x, cell_y), ()):
                    if timestamps[index] - timestamps[other] < min_time:
                        continue
                    delta = point - xy[other]
                    if float(delta @ delta) <= radius_squared:
                        pairs.append((other, index))
        buckets.setdefault(cell, []).append(index)
    return np.asarray(pairs, dtype=np.int64).reshape(-1, 2)


def trajectory_metrics(xyz, pairs):
    steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    endpoint = xyz[-1] - xyz[0]
    dz = np.abs(xyz[pairs[:, 1], 2] - xyz[pairs[:, 0], 2])
    return {
        'endpoint_xy': float(np.linalg.norm(endpoint[:2])),
        'endpoint_z': float(abs(endpoint[2])),
        'max_step': float(steps.max()),
        'z_mean': float(dz.mean()),
        'z_p90': float(np.percentile(dz, 90)),
        'z_max': float(dz.max()),
    }


def compare(args):
    source = load_pgo_poses(args.source)
    hba = load_hba_poses(args.hba)
    if len(source) != len(hba):
        raise ValueError('PGO and HBA pose counts differ')

    normalized_source = normalize_pgo_poses(source)
    pairs = nearby_revisit_pairs(
        normalized_source[:, :2], source[:, 1], args.radius, args.min_time)
    if len(pairs) < args.min_pairs:
        recommendation = 'keep_pgo'
        reason = f'insufficient_revisit_pairs:{len(pairs)}<{args.min_pairs}'
        lines = [
            f'recommendation={recommendation}',
            f'reason={reason}',
            f'revisit_pairs={len(pairs)}',
        ]
    else:
        pgo = trajectory_metrics(normalized_source[:, :3], pairs)
        hba_metrics = trajectory_metrics(hba[:, :3], pairs)
        improves_z = (
            hba_metrics['z_p90'] <= pgo['z_p90'] * 0.9
            and hba_metrics['z_mean'] <= pgo['z_mean'] * 0.9
            and hba_metrics['z_max'] <= pgo['z_max'] * 1.05)
        preserves_topology = (
            hba_metrics['endpoint_xy'] <= pgo['endpoint_xy'] + 0.25
            and hba_metrics['max_step'] <= pgo['max_step'] + 0.05)
        recommendation = 'keep_hba' if improves_z and preserves_topology else 'keep_pgo'
        reason = (
            'z_improved_and_topology_preserved' if recommendation == 'keep_hba'
            else 'quality_gate_not_met')
        lines = [
            f'recommendation={recommendation}',
            f'reason={reason}',
            f'revisit_pairs={len(pairs)}',
        ]
        for name, metrics in (('pgo', pgo), ('hba', hba_metrics)):
            lines.extend(f'{name}_{key}={value:.6f}' for key, value in metrics.items())

    text = '\n'.join(lines) + '\n'
    args.output.write_text(text, encoding='utf-8')
    print(text, end='')


def main():
    parser = argparse.ArgumentParser(description='Prepare and compare PGO/HBA poses')
    commands = parser.add_subparsers(dest='command', required=True)

    prepare_parser = commands.add_parser('prepare')
    prepare_parser.add_argument('source', type=Path)
    prepare_parser.add_argument('output', type=Path)
    prepare_parser.set_defaults(function=prepare)

    export_parser = commands.add_parser('export')
    export_parser.add_argument('source', type=Path)
    export_parser.add_argument('hba', type=Path)
    export_parser.add_argument('output', type=Path)
    export_parser.set_defaults(function=export)

    compare_parser = commands.add_parser('compare')
    compare_parser.add_argument('source', type=Path)
    compare_parser.add_argument('hba', type=Path)
    compare_parser.add_argument('output', type=Path)
    compare_parser.add_argument('--radius', type=float, default=1.0)
    compare_parser.add_argument('--min-time', type=float, default=300.0)
    compare_parser.add_argument('--min-pairs', type=int, default=20)
    compare_parser.set_defaults(function=compare)

    args = parser.parse_args()
    args.function(args)


if __name__ == '__main__':
    main()
