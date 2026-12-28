#!/usr/bin/env python3
"""Create a copy of the Nürburgring map with one static obstacle.

The obstacle is a filled square centered on the raceline at a chosen arc
length. It is used only for the LiDAR safety stop test.
"""

import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--raceline', required=True)
    parser.add_argument('--map-yaml', required=True)
    parser.add_argument('--map-png', required=True)
    parser.add_argument('--s', type=float, default=100.0)
    parser.add_argument('--obstacle-size', type=float, default=0.8)
    parser.add_argument('--output-base', required=True)
    args = parser.parse_args()

    way = np.loadtxt(args.raceline, delimiter=',', skiprows=1)
    path = way[:, :2]
    s = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1])))))
    s = s[:len(path)]
    idx = int(np.argmin(np.abs(s - args.s)))
    x, y = path[idx]

    with open(args.map_yaml) as handle:
        metadata = yaml.safe_load(handle)
    image = Image.open(args.map_png).convert('L')
    draw = ImageDraw.Draw(image)
    resolution = float(metadata['resolution'])
    origin_x, origin_y, _ = metadata['origin']
    size_px = max(1, int(round(args.obstacle_size / resolution)))
    col = int(round((x - origin_x) / resolution))
    row = image.height - 1 - int(round((y - origin_y) / resolution))
    half = size_px // 2
    draw.rectangle(
        [col - half, row - half, col - half + size_px, row - half + size_px],
        fill=0,
    )

    output_base = Path(args.output_base)
    output_base.parent.mkdir(parents=True, exist_ok=True)
    image.save(output_base.with_suffix('.png'))
    metadata['image'] = output_base.name + '.png'
    with open(output_base.with_suffix('.yaml'), 'w') as handle:
        yaml.safe_dump(metadata, handle, sort_keys=False)

    print(
        f'placed {args.obstacle_size:.2f} m obstacle at s={s[idx]:.2f} m '
        f'({x:.2f}, {y:.2f}); pixel ({col}, {row})'
    )


if __name__ == '__main__':
    main()
