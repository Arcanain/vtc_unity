#!/usr/bin/env python3
"""Draw the city hall cloud in the building's own axes: elevations of the walls and cross sections.

Usage: building_views.py CITY_HALL_NPZ OUT_DIR
u runs along the north wall (west to east), v is across it (north positive), z is the height over the walkway.
Also saves the turned points as building_points.npz (u, v, z, intensity) for the later steps.
"""
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.argv, ARGS = sys.argv[:1], sys.argv[1:]
from crop_cloud import to_map  # noqa: E402

CORNER = np.array([93.9, 16.6])   # [m] map, north-east corner of the building
YAW = math.radians(15.15)
RANGE = ((-100.0, 35.0), (-45.0, 30.0))  # [m] u, v


def to_building(xy):
    c, s = math.cos(YAW), math.sin(YAW)
    return (xy - CORNER) @ np.array([[c, -s], [s, c]])


def show(ax, a, b, color, box, cell, title):
    shape = (int((box[3] - box[2]) / cell), int((box[1] - box[0]) / cell))
    i, j = ((b - box[2]) / cell).astype(int), ((a - box[0]) / cell).astype(int)
    ok = (a >= box[0]) & (b >= box[2]) & (i < shape[0]) & (j < shape[1])
    k = i[ok] * shape[1] + j[ok]
    n = np.bincount(k, minlength=shape[0] * shape[1])
    s = np.bincount(k, color[ok], minlength=shape[0] * shape[1])
    image = np.where(n > 0, s / np.maximum(n, 1), np.nan).reshape(shape)
    ax.imshow(image, origin='lower', extent=box, cmap='viridis', vmin=0, vmax=np.nanpercentile(image, 97), interpolation='nearest')
    ax.set_title(title, fontsize=9)


def main():
    data, out = np.load(ARGS[0]), Path(ARGS[1])
    xyz = data['xyz']
    uv = to_building(to_map(xyz[:, :2].astype(float)))
    ok = (uv[:, 0] > RANGE[0][0]) & (uv[:, 0] < RANGE[0][1]) & (uv[:, 1] > RANGE[1][0]) & (uv[:, 1] < RANGE[1][1])
    u, v, z, c = uv[ok, 0], uv[ok, 1], xyz[ok, 2].astype(float), data['intensity'][ok]
    walk = (u > -60) & (u < -30) & (v > 1) & (v < 3)
    base = np.percentile(z[walk], 5)
    z = z - base
    print('通路の高さ（点群の z） %.3f m、%d 点' % (base, len(u)))
    np.savez(out / 'building_points.npz', p=np.c_[u, v, z].astype(np.float32), intensity=c, base=base)
    fig, axes = plt.subplots(5, 1, figsize=(20, 22))
    near = (v > -1.5) & (v < 0.6)
    show(axes[0], u[near], z[near], c[near], (-95, 5, -1, 16), 0.05, 'north wall, v -1.5..0.6')
    near = (v > 0.6) & (v < 6)
    show(axes[1], u[near], z[near], c[near], (-95, 5, -1, 16), 0.05, 'columns and canopy, v 0.6..6')
    near = (u > -1.2) & (u < 1.0)
    show(axes[2], v[near], z[near], c[near], (-45, 10, -1, 16), 0.05, 'east wall, u -1.2..1.0')
    near = (u > 1.0) & (u < 8)
    show(axes[3], v[near], z[near], c[near], (-45, 10, -1, 16), 0.05, 'east side, u 1..8')
    near = (v > -12) & (v < 12) & (z > 2.2) & (z < 8)
    show(axes[4], u[near], v[near], z[near], (-95, 12, -12, 12), 0.05, 'plan, colour = mean z of 2.2..8 m')
    fig.tight_layout()
    fig.savefig(out / 'elevations.png', dpi=75)
    fig, axes = plt.subplots(3, 3, figsize=(20, 15))
    for ax, at in zip(axes.flat, (-75, -60, -45, -30, -18, -10, -4, -1)):
        near = np.abs(u - at) < 0.4
        show(ax, v[near], z[near], c[near], (-8, 14, -1, 9), 0.03, 'section at u=%g' % at)
    near = np.abs(v + 15) < 0.4
    show(axes[2, 2], u[near], z[near], c[near], (-6, 22, -1, 9), 0.03, 'section at v=-15')
    fig.tight_layout()
    fig.savefig(out / 'sections.png', dpi=75)


if __name__ == '__main__':
    main()
