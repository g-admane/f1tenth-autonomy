"""Unit tests for the LiDAR safety mapping."""

import math

from my_racing_controller.safety_logic import (
    front_clearance, residual_clearance, speed_limit, stopping_distance,
    time_to_collision
)


def test_front_clearance_uses_forward_sector_only():
    ranges = [10.0] * 11
    ranges[5] = 0.65
    ranges[10] = 0.2
    angle_min = -math.radians(30.0)
    increment = math.radians(6.0)
    assert math.isclose(
        front_clearance(ranges, angle_min, increment, math.radians(12.0)),
        0.65,
    )


def test_front_clearance_ignores_side_beams():
    ranges = [8.0] * 11
    ranges[0] = 0.1
    angle_min = -math.radians(30.0)
    increment = math.radians(6.0)
    assert math.isclose(
        front_clearance(ranges, angle_min, increment, math.radians(12.0)),
        8.0,
    )


def test_front_clearance_handles_empty_scan():
    assert front_clearance([], 0.0, 1.0, 0.2) == float('inf')


def test_stopping_distance_uses_speed_and_floor():
    assert stopping_distance(0.0, 9.51, 0.05, 0.0, 0.6) == 0.6
    assert math.isclose(
        stopping_distance(4.0, 9.51, 0.05, 0.0, 0.6),
        1.0412,
        rel_tol=1e-3,
    )


def test_time_to_collision_handles_stationary_case():
    assert time_to_collision(2.0, 4.0) == 0.5
    assert time_to_collision(float('inf'), 4.0) == float('inf')
    assert time_to_collision(2.0, 0.0) == float('inf')


def test_speed_limit_clear_and_stop_cases():
    limit, stop_distance, ttc = speed_limit(
        2.0, 4.0, 9.51, 0.05, 0.0, 0.6, 0.6, 0.15, 0.4, 0.4, 4.0
    )
    assert limit == 4.0
    assert math.isclose(stop_distance, 1.0412, rel_tol=1e-3)
    assert math.isclose(ttc, 0.5)

    limit, _, _ = speed_limit(
        0.5, 4.0, 9.51, 0.05, 0.0, 0.6, 0.6, 0.15, 0.4, 0.4, 4.0
    )
    assert limit == 0.0


def test_speed_limit_uses_the_ttc_branch():
    limit, stop_distance, ttc = speed_limit(
        1.0, 4.0, 100.0, 0.0, 0.0, 0.1, 0.5, 0.15, 0.4, 0.4, 4.0
    )
    assert math.isclose(stop_distance, 0.1)
    assert math.isclose(ttc, 0.25)
    assert math.isclose(limit, 1.84)


def test_speed_limit_uses_the_distance_branch():
    limit, stop_distance, ttc = speed_limit(
        1.2, 4.0, 9.51, 0.05, 0.0, 0.6, 0.6, 0.15, 0.4, 0.4, 4.0
    )
    assert math.isclose(stop_distance, 1.0412, rel_tol=1e-3)
    assert math.isclose(ttc, 0.3)
    assert math.isclose(limit, 1.35, rel_tol=2e-2)


def test_residual_clearance_ignores_known_map_returns():
    expected = [5.0, 5.0, 5.0, 5.0, 5.0]
    actual = [5.0, 5.0, 5.0, 5.0, 5.0]
    assert residual_clearance(
        actual, expected, -0.2, 0.1, 0.2, 0.2
    ) == float('inf')


def test_residual_clearance_finds_unmapped_object():
    expected = [5.0, 5.0, 5.0, 5.0, 5.0]
    actual = [5.0, 5.0, 1.2, 5.0, 5.0]
    assert math.isclose(
        residual_clearance(actual, expected, -0.2, 0.1, 0.2, 0.2),
        1.2,
    )


def test_residual_clearance_ignores_side_object():
    expected = [5.0, 5.0, 5.0, 5.0, 5.0]
    actual = [1.2, 5.0, 5.0, 5.0, 5.0]
    assert residual_clearance(
        actual, expected, -0.2, 0.1, 0.1, 0.2
    ) == float('inf')


def test_residual_clearance_rejects_isolated_beam():
    expected = [5.0] * 7
    actual = [5.0, 5.0, 1.2, 5.0, 5.0, 5.0, 5.0]
    assert residual_clearance(
        actual, expected, -0.3, 0.1, 0.3, 0.2, min_cluster_beams=3
    ) == float('inf')


def test_residual_clearance_accepts_beam_cluster():
    expected = [5.0] * 7
    actual = [5.0, 1.2, 1.3, 1.4, 5.0, 5.0, 5.0]
    assert math.isclose(
        residual_clearance(actual, expected, -0.3, 0.1, 0.3, 0.2,
                           min_cluster_beams=3),
        1.2,
    )
