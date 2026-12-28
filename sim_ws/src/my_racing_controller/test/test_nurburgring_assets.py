"""Checks that the Nürburgring map and raceline agree with each other."""

from pathlib import Path

import numpy as np
from PIL import Image
import yaml


def _package_dir():
    return Path(__file__).resolve().parent.parent


def test_raceline_shape_and_length():
    raceline = np.loadtxt(
        _package_dir() / 'config' / 'nuerburgring_raceline.csv',
        delimiter=',',
        skiprows=1,
    )
    assert raceline.shape == (2170, 5)
    path = raceline[:, :2]
    segment = np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))
    length = segment.sum() + np.hypot(*(path[0] - path[-1]))
    assert abs(length - 433.89) < 0.02
    assert raceline[:, 4].min() > 4.0
    assert raceline[:, 4].max() <= 8.0


def test_every_raceline_point_is_on_free_space():
    package = _package_dir()
    raceline = np.loadtxt(
        package / 'config' / 'nuerburgring_raceline.csv',
        delimiter=',',
        skiprows=1,
    )
    with open(package / 'maps' / 'Nuerburgring_map.yaml') as handle:
        metadata = yaml.safe_load(handle)
    image = np.array(Image.open(package / 'maps' / 'Nuerburgring_map.png'))
    image = np.flipud(image)
    resolution = float(metadata['resolution'])
    origin_x, origin_y, _ = metadata['origin']
    columns = ((raceline[:, 0] - origin_x) / resolution).astype(int)
    rows = ((raceline[:, 1] - origin_y) / resolution).astype(int)
    assert np.all(image[rows, columns] > 128)


def test_steering_straight_and_turn_directions():
    from my_racing_controller.pure_pursuit_node import PurePursuitNode

    pose = np.array([0.0, 0.0])
    straight = PurePursuitNode._compute_steering(pose, 0.0, np.array([2.0, 0.0]))
    left = PurePursuitNode._compute_steering(pose, 0.0, np.array([2.0, 0.5]))
    right = PurePursuitNode._compute_steering(pose, 0.0, np.array([2.0, -0.5]))
    assert abs(straight) < 1e-9
    assert left > 0.0
    assert right < 0.0
    assert abs(left) <= 0.4
