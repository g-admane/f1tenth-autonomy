#!/usr/bin/env python3
"""Create a short lateral cut-in path from the Nürburgring raceline."""

import argparse
import math

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--raceline', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--start-s', type=float, default=35.0)
    parser.add_argument('--hold-until-s', type=float, default=40.0)
    parser.add_argument('--merge-by-s', type=float, default=45.0)
    parser.add_argument('--offset', type=float, default=0.35)
    args = parser.parse_args()

    data = np.loadtxt(args.raceline, delimiter=',', skiprows=1)
    xy = data[:, :2]
    psi = data[:, 2]
    speed = data[:, 4]
    seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    s = np.concatenate(([0.0], np.cumsum(seg)))
    s = s[:len(xy)]

    # Right-hand normal for a path with heading psi.
    nx = np.sin(psi)
    ny = -np.cos(psi)
    offset = np.zeros_like(s)
    for i, value in enumerate(s):
        if value < args.start_s:
            offset[i] = 0.0
        elif value <= args.hold_until_s:
            offset[i] = args.offset
        elif value < args.merge_by_s:
            fraction = (args.merge_by_s - value) / (args.merge_by_s - args.hold_until_s)
            offset[i] = args.offset * fraction
        else:
            offset[i] = 0.0

    path = np.column_stack((xy[:, 0] + nx * offset, xy[:, 1] + ny * offset))
    path_psi = np.arctan2(
        np.roll(path[:, 1], -1) - path[:, 1],
        np.roll(path[:, 0], -1) - path[:, 0],
    )
    path_psi = np.unwrap(path_psi)
    path_seg = np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))
    path_s = np.concatenate(([0.0], np.cumsum(path_seg)))
    kappa = np.gradient(path_psi, path_s)
    with open(args.output, 'w') as handle:
        handle.write('x,y,psi,kappa,vx\n')
        for index in range(len(path)):
            handle.write(
                f'{path[index, 0]:.8f},{path[index, 1]:.8f},'
                f'{path_psi[index]:.8f},{kappa[index]:.8f},{speed[index]:.8f}\n'
            )
    print(
        f'wrote {args.output}: {len(path)} points, offset {args.offset:.2f} m, '
        f'hold {args.start_s:.1f}-{args.hold_until_s:.1f} m, '
        f'merge by {args.merge_by_s:.1f} m'
    )


if __name__ == '__main__':
    main()
