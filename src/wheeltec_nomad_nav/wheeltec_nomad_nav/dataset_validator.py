"""Validate NoMaD trajectory folders and report metric waypoint spacing."""

import argparse
from pathlib import Path
import pickle
import sys

import cv2
import numpy as np


def _trajectory_directories(root: Path):
    return sorted(
        path for path in root.iterdir()
        if path.is_dir() and (path / 'traj_data.pkl').is_file()
    )


def validate_trajectory(
    path: Path,
    context_size: int,
    prediction_horizon: int,
    waypoint_spacing: int,
    end_slack: int,
):
    errors = []
    with (path / 'traj_data.pkl').open('rb') as source:
        data = pickle.load(source)

    if not isinstance(data, dict):
        return None, ['traj_data.pkl is not a dictionary']
    if 'position' not in data or 'yaw' not in data:
        return None, ['traj_data.pkl must contain position and yaw']

    positions = np.asarray(data['position'])
    yaws = np.asarray(data['yaw'])
    if positions.ndim != 2 or positions.shape[1] != 2:
        errors.append(f'position has invalid shape {positions.shape}, expected [T, 2]')
    if yaws.ndim != 1:
        errors.append(f'yaw has invalid shape {yaws.shape}, expected [T]')
    if positions.ndim == 2 and yaws.ndim == 1 and len(positions) != len(yaws):
        errors.append(f'position/yaw length mismatch: {len(positions)} != {len(yaws)}')
    if not np.isfinite(positions).all() or not np.isfinite(yaws).all():
        errors.append('position or yaw contains NaN/Inf')

    frame_count = len(positions) if positions.ndim == 2 else 0
    image_indices = []
    for image_path in path.glob('*.jpg'):
        try:
            image_indices.append(int(image_path.stem))
        except ValueError:
            errors.append(f'non-numeric image filename: {image_path.name}')
    image_indices.sort()
    expected_indices = list(range(frame_count))
    if image_indices != expected_indices:
        missing = sorted(set(expected_indices) - set(image_indices))
        extra = sorted(set(image_indices) - set(expected_indices))
        errors.append(
            f'image sequence mismatch: images={len(image_indices)}, frames={frame_count}, '
            f'missing={missing[:10]}, extra={extra[:10]}'
        )

    image_shape = None
    for image_index in image_indices:
        image_path = path / f'{image_index}.jpg'
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None:
            errors.append(f'cannot decode image: {image_path.name}')
            continue
        if image_shape is None:
            image_shape = image.shape
        elif image.shape != image_shape:
            errors.append(
                f'image shape changed at {image_path.name}: '
                f'{image.shape} != {image_shape}'
            )

    begin = context_size * waypoint_spacing
    end = frame_count - end_slack - prediction_horizon * waypoint_spacing
    usable_samples = max(end - begin, 0)
    if usable_samples == 0:
        errors.append('trajectory has no usable training samples with current horizons')

    distances = (
        np.linalg.norm(np.diff(positions, axis=0), axis=1)
        if frame_count > 1 and positions.ndim == 2 else np.asarray([])
    )
    stats = {
        'frames': frame_count,
        'usable_samples': usable_samples,
        'distances': distances,
        'mean_spacing': float(np.mean(distances)) if distances.size else 0.0,
        'median_spacing': float(np.median(distances)) if distances.size else 0.0,
        'max_spacing': float(np.max(distances)) if distances.size else 0.0,
        'stationary_fraction': (
            float(np.mean(distances < 1e-3)) if distances.size else 0.0
        ),
    }
    return stats, errors


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(
        description='Validate NoMaD trajectories and compute waypoint spacing.'
    )
    parser.add_argument('data_root', type=Path)
    parser.add_argument('--context-size', type=int, default=3)
    parser.add_argument('--prediction-horizon', type=int, default=8)
    parser.add_argument('--waypoint-spacing', type=int, default=1)
    parser.add_argument('--end-slack', type=int, default=0)
    args = parser.parse_args(argv)

    if not args.data_root.is_dir():
        parser.error(f'not a directory: {args.data_root}')

    trajectories = _trajectory_directories(args.data_root)
    if not trajectories:
        parser.error(f'no trajectory folders found under {args.data_root}')

    all_distances = []
    total_frames = 0
    total_samples = 0
    error_count = 0
    print('trajectory,frames,usable,mean_m,median_m,max_m,stationary_pct,status')
    for trajectory in trajectories:
        try:
            stats, errors = validate_trajectory(
                trajectory,
                args.context_size,
                args.prediction_horizon,
                args.waypoint_spacing,
                args.end_slack,
            )
        except Exception as exc:  # Keep validating the remaining trajectories.
            stats, errors = None, [f'cannot read trajectory: {exc}']

        if stats is None:
            print(f'{trajectory.name},0,0,0,0,0,0,ERROR')
        else:
            total_frames += stats['frames']
            total_samples += stats['usable_samples']
            all_distances.extend(stats['distances'].tolist())
            status = 'ERROR' if errors else 'OK'
            print(
                f"{trajectory.name},{stats['frames']},{stats['usable_samples']},"
                f"{stats['mean_spacing']:.5f},{stats['median_spacing']:.5f},"
                f"{stats['max_spacing']:.5f},"
                f"{100.0 * stats['stationary_fraction']:.1f},{status}"
            )
        for error in errors:
            error_count += 1
            print(f'  {trajectory.name}: {error}', file=sys.stderr)

    distances = np.asarray(all_distances, dtype=np.float64)
    print('\nSummary')
    print(f'  trajectories: {len(trajectories)}')
    print(f'  frames: {total_frames}')
    print(f'  usable training samples: {total_samples}')
    if distances.size:
        print(f'  mean metric waypoint spacing: {np.mean(distances):.6f} m')
        print(f'  median metric waypoint spacing: {np.median(distances):.6f} m')
        print(f'  99th percentile spacing: {np.percentile(distances, 99):.6f} m')
    print(f'  validation errors: {error_count}')

    if error_count:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
