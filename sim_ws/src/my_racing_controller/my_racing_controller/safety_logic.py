"""Pure functions for the LiDAR safety layer."""

import math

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


def residual_clearance(actual_ranges, expected_ranges, angle_min,
                       angle_increment, front_half_angle_rad, residual_threshold,
                       min_cluster_beams=1):
    """Return the nearest range that is closer than the map prediction."""
    actual = np.asarray(actual_ranges, dtype=float)
    expected = np.asarray(expected_ranges, dtype=float)
    if actual.size == 0 or actual.size != expected.size:
        return float('inf')
    angles = angle_min + np.arange(actual.size) * angle_increment
    in_cone = np.abs(angles) <= front_half_angle_rad
    valid = in_cone & np.isfinite(actual) & np.isfinite(expected) & (actual > 0.05)
    unknown = valid & (actual < expected - residual_threshold)
    if min_cluster_beams > 1 and np.any(unknown):
        selected = np.zeros_like(unknown)
        indices = np.flatnonzero(unknown)
        groups = np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)
        for group in groups:
            if group.size >= min_cluster_beams:
                selected[group] = True
        unknown = selected
    if not np.any(unknown):
        return float('inf')
    return float(actual[unknown].min())


def stopping_distance(velocity, max_deceleration, reaction_time,
                      stop_margin, min_stop_distance):
    """
    Return the distance needed to stop from the current speed.

    The kinematic term is v^2 / (2 a). The reaction term is v * t_react. A
    configured minimum prevents the car from creeping into a close obstacle at
    very low speed.
    """
    speed = max(0.0, float(velocity))
    if max_deceleration <= 0.0:
        return float('inf')
    kinematic = speed * speed / (2.0 * max_deceleration)
    kinematic += speed * max(0.0, float(reaction_time)) + max(0.0, float(stop_margin))
    return max(float(min_stop_distance), kinematic)


def time_to_collision(clearance, velocity):
    """Return clearance / speed, or infinity when speed is near zero."""
    if not math.isfinite(clearance):
        return float('inf')
    speed = max(0.0, float(velocity))
    if speed <= 1e-6:
        return float('inf')
    return max(0.0, float(clearance)) / speed


def speed_limit(clearance, velocity, max_deceleration, reaction_time,
                stop_margin, min_stop_distance, slow_gap, ttc_stop,
                ttc_slow, min_speed, max_speed):
    """
    Map clearance and speed to a speed limit, stopping distance, and TTC.

    The safety limit is zero below the stopping distance or below the emergency
    TTC. Above the slow distance and slow TTC it returns max_speed. Between
    those states it blends using the smaller of the distance and TTC factors.
    """
    stop_distance = stopping_distance(
        velocity, max_deceleration, reaction_time, stop_margin, min_stop_distance
    )
    ttc = time_to_collision(clearance, velocity)

    if clearance <= stop_distance or ttc <= ttc_stop:
        return 0.0, stop_distance, ttc

    slow_distance = stop_distance + max(0.0, float(slow_gap))
    if clearance >= slow_distance and ttc >= ttc_slow:
        return float(max_speed), stop_distance, ttc

    if slow_gap <= 0.0 or ttc_slow <= ttc_stop:
        return 0.0, stop_distance, ttc

    distance_factor = (clearance - stop_distance) / slow_gap
    ttc_factor = (ttc - ttc_stop) / (ttc_slow - ttc_stop)
    factor = max(0.0, min(1.0, float(distance_factor), float(ttc_factor)))
    limit = min_speed + (max_speed - min_speed) * factor
    return float(limit), stop_distance, ttc
