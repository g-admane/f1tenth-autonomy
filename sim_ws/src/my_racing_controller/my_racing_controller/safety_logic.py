"""Pure functions for the LiDAR safety layer."""

import numpy as np


def front_clearance(ranges, angle_min, angle_increment, front_half_angle_rad):
    """Return the minimum finite range inside a forward angular sector."""
    arr = np.asarray(ranges, dtype=float)
    if arr.size == 0:
        return float('inf')
    angles = angle_min + np.arange(arr.size) * angle_increment
    mask = np.abs(angles) <= front_half_angle_rad
    selected = arr[mask]
    selected = selected[np.isfinite(selected)]
    if selected.size == 0:
        return float('inf')
    return float(selected.min())


def speed_limit(clearance, stop_distance, slow_distance, min_speed, max_speed):
    """
    Map a front clearance to a safe speed limit.

    Below stop_distance the limit is zero. Above slow_distance the limit is
    max_speed. In between it rises linearly from min_speed to max_speed.
    """
    if not np.isfinite(clearance):
        return float(max_speed)
    if clearance <= stop_distance:
        return 0.0
    if clearance >= slow_distance:
        return float(max_speed)
    span = slow_distance - stop_distance
    if span <= 0.0:
        return 0.0
    fraction = (clearance - stop_distance) / span
    fraction = max(0.0, min(1.0, float(fraction)))
    return float(min_speed + (max_speed - min_speed) * fraction)
