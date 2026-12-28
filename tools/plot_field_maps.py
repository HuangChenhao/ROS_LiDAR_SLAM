#!/usr/bin/env python3
"""Plot four independent 24 July occupancy grids and map-frame XY tracks."""
import argparse
import csv
from pathlib import Path
import re

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
import numpy as np
import yaml

CASES = (
    ('121038_cartographer', 'Cartographer', 'trajectory_optimized.csv'),
    ('121821_slam_toolbox', 'SLAM Toolbox', 'trajectory.csv'),
    ('122225_rtabmap', 'RTAB-Map 2D', 'trajectory.csv'),
    ('123310_gmapping', 'GMapping', 'trajectory.csv'),
)


def draw(ax, folder, title, source):
    meta = yaml.safe_load((folder / 'map.yaml').read_text(encoding='utf-8'))
    x0, y0, yaw = meta['origin']
    res = meta['resolution']
    pgm = (folder / 'map.pgm').read_bytes()
    header = re.match(rb'P5\n(\d+) (\d+)\n255\n', pgm)
    if yaw != 0 or header is None or meta['negate'] != 0:
        raise ValueError(f'Unsupported grid in {folder.name}')
    w, h = map(int, header.groups())
    grid = np.frombuffer(pgm, dtype=np.uint8, offset=header.end()).reshape(h, w)
    with (folder / source).open(encoding='utf-8', newline='') as f:
        x, y = zip(*[(float(p['x']), float(p['y'])) for p in csv.DictReader(f)])
    # Keep every known cell and every track point. Crop only unknown margins.
    i, j = np.nonzero(grid != 205)
    left = min(x0 + j.min() * res, min(x))
    right = max(x0 + (j.max() + 1) * res, max(x))
    bottom = min(y0 + (h - i.max() - 1) * res, min(y))
    top = max(y0 + (h - i.min()) * res, max(y))
    mx, my = (left + right) / 2, (bottom + top) / 2
    radius = max(right - left, (top - bottom) / 1.15) * 0.53
    ax.set_facecolor('#e4ecee')
    ax.imshow(grid, extent=(x0, x0 + w*res, y0, y0 + h*res), origin='upper',
              cmap=ListedColormap(['#12384a', '#e4ecee', '#ffffff']),
              norm=BoundaryNorm([-1, 100, 230, 256], 3), interpolation='nearest')
    ax.plot(x, y, color='#dc542d', lw=1.65, solid_capstyle='round')
    ax.scatter([x[0]], [y[0]], s=58, marker='o', facecolor='#087f79',
               edgecolor='white', linewidth=1.1, zorder=5)
    ax.scatter([x[-1]], [y[-1]], s=45, marker='s', facecolor='#dc542d',
               edgecolor='white', linewidth=1.1, zorder=6)
    ax.set_xlim(mx-radius, mx+radius)
    ax.set_ylim(my-1.15*radius, my+1.15*radius)
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.text(0, 1.125, title, color='#12384a', fontsize=16, fontweight='bold',
            transform=ax.transAxes)
    t = folder.name[9:15]
    ax.text(0, 1.043, f'{t[:2]}:{t[2:4]}:{t[4:]}    /    {w} × {h}',
            fontsize=11, color='#3b6170', transform=ax.transAxes)
    scale = 5 / (2 * radius)
    ax.plot([0, scale], [-.06, -.06], color='#12384a', lw=2.2,
            transform=ax.transAxes, clip_on=False, solid_capstyle='butt')
    ax.text(scale + .03, -.06, '5 m', color='#12384a', va='center',
            fontsize=10, transform=ax.transAxes)


def plot(root, output):
    fig, axes = plt.subplots(1, 4, figsize=(16, 5.85), facecolor='#f9fbfc')
    fig.subplots_adjust(left=.022, right=.978, top=.82, bottom=.105, wspace=.075)
    for ax, (suffix, title, track) in zip(axes, CASES):
        draw(ax, root / ('20260724_' + suffix + '_gear1'), title, track)
    with output.open('xb') as f:
        fig.savefig(f, format='png', dpi=140)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('field_sessions'))
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    plot(args.root, args.out)
