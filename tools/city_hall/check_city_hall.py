#!/usr/bin/env python3
"""Compare the built mesh with the cloud: how far the points near the robot's route are from the mesh.

Usage: check_city_hall.py BUILDING_POINTS_NPZ OUT_DIR
Also draws the two together at the height of the robot's LiDAR.
"""
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

LIDAR = (0.38, 0.44)   # [m]
STEP = 0.04            # [m] spacing of the samples on the mesh
AREAS = {'北の屋根下': (-80, -47, 0.5, 5.6), '北の通路': (-47, -1, 0.5, 5.6), '東の屋根下': (-0.6, 4.5, -29, 5)}

p = np.load(sys.argv[1])['p'].astype(float)
out = Path(sys.argv[2])
mesh = np.load(out / 'mesh.npz')
q, kind, names = mesh['quads'].astype(float), mesh['kind'], list(mesh['names'])
n = max(2, int(np.ceil(1.0 / STEP)))
a, b = np.meshgrid((np.arange(n) + 0.5) / n, (np.arange(n) + 0.5) / n)
a, b = a.ravel()[None, :, None], b.ravel()[None, :, None]
ground = kind == names.index('ground')
big = ~ground & (kind != names.index('hedge'))


def samples(part, every):
    s, t = a[:, ::every], b[:, ::every]
    k = q[part][:, :, None]
    return ((k[:, 0] * (1 - s) + k[:, 1] * s) * (1 - t) + (k[:, 3] * (1 - s) + k[:, 2] * s) * t).reshape(-1, 3)


parts = [(big, 1), (kind == names.index('hedge'), 10), (ground, 23)]
points = np.concatenate([samples(*k) for k in parts])
normals = np.cross(q[:, 2] - q[:, 0], q[:, 3] - q[:, 1])
normals /= np.maximum(np.linalg.norm(normals, axis=1), 1e-9)[:, None]
normals = np.concatenate([np.repeat(normals[k], a[:, ::every].shape[1], 0) for k, every in parts])
tree = cKDTree(points)


def distance(x):
    """Distance to the nearest face: across it when the nearest sample is next to the point, else straight."""
    d, i = tree.query(x, workers=8)
    across = np.abs(((x - points[i]) * normals[i]).sum(1))
    return np.where(np.sqrt(np.maximum(d ** 2 - across ** 2, 0)) < 0.06, across, d)


rng = np.random.default_rng(0)
for name, (u0, u1, v0, v1) in AREAS.items():
    r = p[(p[:, 0] > u0) & (p[:, 0] < u1) & (p[:, 1] > v0) & (p[:, 1] < v1)]
    for what, lo, hi in (('高さ 0.2〜3.5 m', 0.2, 3.5), ('LiDAR の高さ', *LIDAR), ('床', -0.4, 0.1)):
        k = r[(r[:, 2] > lo) & (r[:, 2] < hi)]
        k = k[rng.choice(len(k), min(len(k), 60000), replace=False)]
        d = distance(k)
        print('%s %-12s 中央 %4.1f cm  90%% %5.1f cm  10 cm 以内 %3.0f %%  （%d 点）' % (name, what, 100 * np.median(d), 100 * np.percentile(d, 90), 100 * (d < 0.1).mean(), len(k)))

fig, ax = plt.subplots(figsize=(20, 11))
k = p[(p[:, 2] > LIDAR[0]) & (p[:, 2] < LIDAR[1]) & (p[:, 0] > -85) & (p[:, 0] < 25)]
ax.plot(k[:, 0], k[:, 1], ',', color='#2a78d6')
z = sum(LIDAR) / 2
for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)):
    e = q[~ground]
    s, t = e[:, i], e[:, j]
    ok = (s[:, 2] - z) * (t[:, 2] - z) < 0
    m = (s + (t - s) * ((z - s[:, 2]) / np.where(ok, t[:, 2] - s[:, 2], 1))[:, None])[ok]
    ax.plot(m[:, 0], m[:, 1], '.', color='#eb6834', ms=2)
ax.set(xlim=(-85, 20), ylim=(-32, 14), aspect='equal', title='LiDAR height: blue = cloud, orange = mesh')
fig.tight_layout()
fig.savefig(out / 'check_lidar_height.png', dpi=75)
