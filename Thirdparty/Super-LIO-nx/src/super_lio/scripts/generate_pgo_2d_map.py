#!/usr/bin/env python3

import argparse
import os
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def load_poses(path):
    poses = []
    with path.open(encoding='utf-8') as stream:
        for line_number, line in enumerate(stream, 1):
            fields = line.split()
            if not fields:
                continue
            if len(fields) != 9:
                raise ValueError(f'{path}:{line_number}: expected 9 fields')
            index = int(fields[0])
            values = [float(value) for value in fields[1:]]
            poses.append((index, *values))
    if not poses:
        raise ValueError(f'no poses found in {path}')
    indices = [pose[0] for pose in poses]
    if indices != list(range(len(poses))):
        raise ValueError('pose indices must be contiguous and start at zero')
    return poses


def load_pcd_xyz(path):
    header = {}
    with path.open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError(f'{path}: incomplete PCD header')
            text = line.decode('ascii').strip()
            if not text or text.startswith('#'):
                continue
            key, *values = text.split()
            key = key.upper()
            header[key] = values
            if key == 'DATA':
                break

        if header['DATA'][0].lower() != 'binary':
            raise ValueError(f'{path}: only binary PCD is supported')
        fields = header['FIELDS']
        sizes = [int(value) for value in header['SIZE']]
        types = header['TYPE']
        counts = [int(value) for value in header.get('COUNT', ['1'] * len(fields))]
        type_map = {
            ('F', 4): '<f4', ('F', 8): '<f8',
            ('I', 1): '<i1', ('I', 2): '<i2', ('I', 4): '<i4', ('I', 8): '<i8',
            ('U', 1): '<u1', ('U', 2): '<u2', ('U', 4): '<u4', ('U', 8): '<u8',
        }
        dtype_fields = []
        for name, size, field_type, count in zip(fields, sizes, types, counts):
            dtype = type_map.get((field_type.upper(), size))
            if dtype is None:
                raise ValueError(f'{path}: unsupported PCD field type {field_type}{size}')
            dtype_fields.append((name, dtype) if count == 1 else (name, dtype, (count,)))
        points = int(header.get('POINTS', header['WIDTH'])[0])
        cloud = np.fromfile(stream, dtype=np.dtype(dtype_fields), count=points)

    missing = {'x', 'y', 'z'} - set(cloud.dtype.names)
    if missing:
        raise ValueError(f'{path}: missing fields {sorted(missing)}')
    return np.column_stack((cloud['x'], cloud['y'], cloud['z'])).astype(np.float64)


def rotate_and_translate(points, pose):
    _, _, tx, ty, _, qw, qx, qy, qz = pose
    rotation_xy = np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),
         2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz),
         2.0 * (qy * qz - qx * qw)],
    ])
    return points @ rotation_xy.T + np.array([tx, ty])


def ray_cells(x0, y0, x1, y1):
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    step_x = 1 if x0 < x1 else -1
    step_y = 1 if y0 < y1 else -1
    error = dx - dy
    while x0 != x1 or y0 != y1:
        yield x0, y0
        twice_error = 2 * error
        if twice_error > -dy:
            error -= dy
            x0 += step_x
        if twice_error < dx:
            error += dx
            y0 += step_y


def build_grid(poses, patch_dir, resolution, min_height, max_height,
               min_range, max_range, angle_increment, padding):
    endpoints_by_pose = []
    all_xy = []
    selected_points = 0

    for pose in poses:
        patch_path = patch_dir / f'{pose[0]}.pcd'
        if not patch_path.is_file():
            raise FileNotFoundError(f'missing patch {patch_path}')
        points = load_pcd_xyz(patch_path)
        ranges = np.hypot(points[:, 0], points[:, 1])
        mask = (
            np.isfinite(points).all(axis=1)
            & (points[:, 2] >= min_height)
            & (points[:, 2] <= max_height)
            & (ranges >= min_range)
            & (ranges <= max_range)
        )
        scan_points = points[mask]
        scan_ranges = ranges[mask]
        angle_bins = np.floor(
            (np.arctan2(scan_points[:, 1], scan_points[:, 0]) + np.pi)
            / angle_increment).astype(np.int32)
        nearest_order = np.lexsort((scan_ranges, angle_bins))
        _, nearest_indices = np.unique(
            angle_bins[nearest_order], return_index=True)
        scan_points = scan_points[nearest_order[nearest_indices]]
        endpoints = rotate_and_translate(scan_points, pose)
        endpoints_by_pose.append(endpoints)
        selected_points += len(endpoints)
        all_xy.append(endpoints)
        all_xy.append(np.array([[pose[2], pose[3]]]))

    if selected_points == 0:
        raise ValueError('height and range filters selected no points')
    bounds = np.vstack(all_xy)
    min_xy = np.floor((bounds.min(axis=0) - padding) / resolution) * resolution
    max_xy = np.ceil((bounds.max(axis=0) + padding) / resolution) * resolution
    width, height = (np.ceil((max_xy - min_xy) / resolution).astype(int) + 1)
    if width * height > 100_000_000:
        raise ValueError(f'grid is too large: {width}x{height}')

    free_evidence = np.zeros((height, width), dtype=np.uint32)
    hit_evidence = np.zeros((height, width), dtype=np.uint32)

    for pose, endpoints in zip(poses, endpoints_by_pose):
        origin = np.floor((np.array([pose[2], pose[3]]) - min_xy) / resolution).astype(int)
        cells = np.floor((endpoints - min_xy) / resolution).astype(int)
        cells = np.unique(cells, axis=0)
        for end_x, end_y in cells:
            for cell_x, cell_y in ray_cells(origin[0], origin[1], end_x, end_y):
                free_evidence[cell_y, cell_x] += 1
            hit_evidence[end_y, end_x] += 1

    observed = (free_evidence + hit_evidence) > 0
    occupied = (hit_evidence > 0) & (2 * hit_evidence >= free_evidence)
    grid = np.full((height, width), 205, dtype=np.uint8)
    grid[observed] = 255
    grid[occupied] = 0
    return grid, min_xy, selected_points, int(observed.sum()), int(occupied.sum())


def save_grid(grid, origin, resolution, output_prefix):
    output_prefix.parent.mkdir(parents=True, exist_ok=True)
    pgm_path = output_prefix.with_suffix('.pgm')
    yaml_path = output_prefix.with_suffix('.yaml')
    temporary_pgm = pgm_path.with_suffix('.pgm.tmp')
    temporary_yaml = yaml_path.with_suffix('.yaml.tmp')

    Image.fromarray(np.flipud(grid), mode='L').save(temporary_pgm, format='PPM')
    with temporary_yaml.open('w', encoding='utf-8') as stream:
        yaml.safe_dump({
            'image': pgm_path.name,
            'mode': 'trinary',
            'resolution': float(resolution),
            'origin': [float(origin[0]), float(origin[1]), 0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25,
        }, stream, sort_keys=False)
    os.replace(temporary_pgm, pgm_path)
    os.replace(temporary_yaml, yaml_path)
    return pgm_path, yaml_path


def main():
    parser = argparse.ArgumentParser(
        description='Generate a 2D occupancy grid from PGO poses and body-frame patches')
    parser.add_argument('session_dir', type=Path)
    parser.add_argument('-o', '--output', type=Path)
    parser.add_argument('--patch-dir', type=Path,
                        help='override patches directory while keeping poses in session_dir')
    parser.add_argument('--resolution', type=float, default=0.1)
    parser.add_argument('--min-height', type=float, default=-0.15)
    parser.add_argument('--max-height', type=float, default=0.3)
    parser.add_argument('--min-range', type=float, default=0.5)
    parser.add_argument('--max-range', type=float, default=20.0)
    parser.add_argument('--angle-increment', type=float, default=0.0087)
    parser.add_argument('--padding', type=float, default=1.0)
    args = parser.parse_args()

    if (args.resolution <= 0 or args.angle_increment <= 0 or
            args.min_range < 0 or args.max_range <= args.min_range):
        parser.error('resolution, angle increment, and ranges must be positive and ordered')
    if args.max_height <= args.min_height or args.padding < 0:
        parser.error('height limits must be ordered and padding must be non-negative')

    session_dir = args.session_dir.resolve()
    output_prefix = (args.output or session_dir / '2d_grid').resolve()
    poses = load_poses(session_dir / 'optimized_poses.txt')
    patch_dir = (args.patch_dir or session_dir / 'patches').resolve()
    patch_indices = sorted(int(path.stem) for path in patch_dir.glob('*.pcd'))
    if patch_indices != list(range(len(poses))):
        raise ValueError('patch indices do not match optimized pose indices')

    grid, origin, selected, observed, occupied = build_grid(
        poses, patch_dir, args.resolution, args.min_height, args.max_height,
        args.min_range, args.max_range, args.angle_increment, args.padding)
    pgm_path, yaml_path = save_grid(grid, origin, args.resolution, output_prefix)
    cells = grid.size
    print(f'poses={len(poses)} patches={len(patch_indices)} selected_points={selected}')
    print(f'grid={grid.shape[1]}x{grid.shape[0]} resolution={args.resolution} origin={origin.tolist()}')
    print(f'known_cells={observed} occupied_cells={occupied} unknown_cells={cells - observed}')
    print(f'saved={pgm_path} {yaml_path}')


if __name__ == '__main__':
    main()
