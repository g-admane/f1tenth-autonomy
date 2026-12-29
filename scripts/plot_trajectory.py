#!/usr/bin/env python3
"""Plot a recorded trajectory over the Nürburgring occupancy map."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--odom-csv', required=True)
    parser.add_argument('--raceline', required=True)
    parser.add_argument('--map-yaml', required=True)
    parser.add_argument('--map-png', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--title', default='F1TENTH Nürburgring baseline')
    parser.add_argument('--opponent-csv', default='')
    args = parser.parse_args()

    odom = np.loadtxt(args.odom_csv, delimiter=',', skiprows=1)
    way = np.loadtxt(args.raceline, delimiter=',', skiprows=1)
    with open(args.map_yaml) as handle:
        meta = yaml.safe_load(handle)

    image = np.array(Image.open(args.map_png))
    # ROS map images use the top-left corner as the image origin. The
    # simulator and map metadata use the lower-left corner, so flip rows.
    image = np.flipud(image)
    res = float(meta['resolution'])
    origin_x, origin_y, _ = meta['origin']
    extent = [
        origin_x,
        origin_x + image.shape[1] * res,
        origin_y,
        origin_y + image.shape[0] * res,
    ]

    fig, ax = plt.subplots(figsize=(10, 10), dpi=150)
    ax.imshow(image, cmap='gray', origin='lower', extent=extent, alpha=0.55)
    ax.plot(way[:, 0], way[:, 1], color='tab:blue', linewidth=0.8, label='raceline')
    ax.plot(odom[:, 1], odom[:, 2], color='tab:red', linewidth=1.2, label='ego')
    if args.opponent_csv:
        opponent = np.loadtxt(args.opponent_csv, delimiter=',', skiprows=1)
        ax.plot(
            opponent[:, 1], opponent[:, 2], color='tab:orange',
            linewidth=1.2, label='opponent'
        )
    ax.scatter(way[0, 0], way[0, 1], color='tab:green', s=20, marker='o', label='start')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(args.title)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper right')
    fig.tight_layout()
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output)
    print(f'wrote {output}')


if __name__ == '__main__':
    main()
