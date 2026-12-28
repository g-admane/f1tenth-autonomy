"""Unit tests for the LiDAR safety mapping."""

import math

from my_racing_controller.safety_logic import front_clearance, speed_limit
import numpy as np


def test_front_clearance_uses_forward_sector_only():
    ranges = np.full(11, 10.0)
    ranges[5] = 0.65
    ranges[10] = 0.2
    angle_min = -math.radians(30.0)
    increment = math.radians(6.0)
    assert math.isclose(
        front_clearance(ranges, angle_min, increment, math.radians(12.0)),
        0.65,
    )


def test_front_clearance_ignores_side_beams():
    ranges = np.full(11, 8.0)
    ranges[0] = 0.1
    angle_min = -math.radians(30.0)
    increment = math.radians(6.0)
    assert math.isclose(
        front_clearance(ranges, angle_min, increment, math.radians(12.0)),
        8.0,
    )


def test_front_clearance_handles_empty_scan():
    assert front_clearance([], 0.0, 1.0, 0.2) == float('inf')


def test_speed_limit_curve():
    assert speed_limit(0.5, 0.6, 1.5, 0.4, 4.0) == 0.0
    assert speed_limit(1.0, 0.6, 1.5, 0.4, 4.0) == 2.0
    assert speed_limit(1.5, 0.6, 1.5, 0.4, 4.0) == 4.0
    assert speed_limit(5.0, 0.6, 1.5, 0.4, 4.0) == 4.0
