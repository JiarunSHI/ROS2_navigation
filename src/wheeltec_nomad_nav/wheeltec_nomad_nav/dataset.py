"""Pure NumPy helpers for constructing NoMaD training samples."""

import numpy as np


def relative_action_waypoints(
    positions,
    yaws,
    current_index: int,
    prediction_horizon: int = 8,
    waypoint_spacing: int = 1,
):
    """Return future cumulative XY positions in the current robot frame.

    The source positions may use any continuous trajectory-local odometry frame.
    Translation and yaw are removed at ``current_index``, so the returned labels
    are invariant to that trajectory's odometry origin.
    """
    positions = np.asarray(positions, dtype=np.float32)
    yaws = np.asarray(yaws, dtype=np.float32)
    if positions.ndim != 2 or positions.shape[1] != 2:
        raise ValueError('positions must have shape [T, 2]')
    if yaws.ndim != 1 or len(yaws) != len(positions):
        raise ValueError('yaws must have shape [T] and match positions')
    if prediction_horizon <= 0 or waypoint_spacing <= 0:
        raise ValueError('prediction_horizon and waypoint_spacing must be positive')
    if current_index < 0 or current_index >= len(positions):
        raise IndexError('current_index is outside the trajectory')

    future_indices = current_index + waypoint_spacing * np.arange(
        1, prediction_horizon + 1
    )
    if future_indices[-1] >= len(positions):
        raise IndexError('trajectory does not contain the requested future horizon')

    displacement = positions[future_indices] - positions[current_index]
    yaw = float(yaws[current_index])
    cosine = np.cos(yaw)
    sine = np.sin(yaw)
    world_to_robot = np.asarray(
        [[cosine, sine], [-sine, cosine]], dtype=np.float32
    )
    return displacement @ world_to_robot.T


def context_indices(
    current_index: int,
    context_size: int = 3,
    context_spacing: int = 1,
):
    """Return oldest-to-current image indices for a context observation."""
    if context_size < 0 or context_spacing <= 0:
        raise ValueError('context_size must be non-negative and spacing positive')
    first = current_index - context_size * context_spacing
    if first < 0:
        raise IndexError('trajectory does not contain the requested context')
    return np.arange(first, current_index + 1, context_spacing, dtype=np.int64)
