#!/usr/bin/env python3
"""Cut the city hall out of the public point cloud and find the ground height under every point.

Usage: crop_cloud.py IN_PCD OUT_NPZ   (binary PCD with float32 x y z intensity; x east, y north)
The box comes from the robot's map and its GNSS reference (gnss_reset.param.yaml).
"""
import math
from pathlib import Path
import sys

import numpy as np
import yaml

CLOUD_ORIGIN = (36.082880, 140.076545)
BOX = ((-40, 150), (-90, 60))   # [m] map x, y
GROUND_CELL = 1.0               # [m]
EARTH = 6378137.0
E2 = 0.00669437999014

geo = yaml.safe_load((Path.home() / 'ros2_ws/src/emcl2/config/gnss_reset.param.yaml').read_text())['gnss_reset']['ros__parameters']['georef']
lat = math.radians(CLOUD_ORIGIN[0])
w = math.sqrt(1 - E2 * math.sin(lat) ** 2)
north = EARTH * (1 - E2) / w ** 3 * math.radians(CLOUD_ORIGIN[0] - geo['lat0'])
east = EARTH / w * math.cos(lat) * math.radians(CLOUD_ORIGIN[1] - geo['lon0'])
SHIFT = np.array([east, north])  # cloud origin seen from the map's GNSS origin
ROTATION = np.array([[math.cos(geo['theta']), math.sin(geo['theta'])], [-math.sin(geo['theta']), math.cos(geo['theta'])]])
OFFSET = np.array([geo['tx'], geo['ty']])


def to_map(east_north):
    return (east_north + SHIFT - OFFSET) @ ROTATION.T


def main():
    with open(sys.argv[1], 'rb') as f:
        start, count = 0, 0
        for line in f:
            start += len(line)
            if line.startswith(b'POINTS'):
                count = int(line.split()[1])
            if line.startswith(b'DATA'):
                assert line.split()[1] == b'binary', line
                break
    cloud = np.memmap(sys.argv[1], '<f4', 'r', offset=start, shape=(count, 4))
    kept, low, high = [], np.full(3, np.inf), np.full(3, -np.inf)
    for i in range(0, count, 8_000_000):
        part = np.asarray(cloud[i:i + 8_000_000])
        low, high = np.minimum(low, part[:, :3].min(0)), np.maximum(high, part[:, :3].max(0))
        m = to_map(part[:, :2].astype(float))
        ok = (m[:, 0] > BOX[0][0]) & (m[:, 0] < BOX[0][1]) & (m[:, 1] > BOX[1][0]) & (m[:, 1] < BOX[1][1])
        kept.append(part[ok])
    p = np.concatenate(kept)
    print('全体 %d 点、範囲 x %.0f〜%.0f y %.0f〜%.0f z %.1f〜%.1f m、切り出し %d 点' % (
        count, low[0], high[0], low[1], high[1], low[2], high[2], len(p)))
    k = np.floor((p[:, :2] - p[:, :2].min(0)) / GROUND_CELL).astype(int)
    shape = k.max(0) + 1
    cell = k[:, 0] * shape[1] + k[:, 1]
    order = np.lexsort((p[:, 2], cell))
    first = np.r_[0, np.flatnonzero(np.diff(cell[order])) + 1]
    size = np.diff(np.r_[first, len(order)])
    ground = np.full(shape[0] * shape[1], np.nan)
    enough = size >= 20
    ground[cell[order[first[enough]]]] = p[order[first[enough] + (size[enough] * 0.03).astype(int)], 2]
    above = p[:, 2] - ground[cell]
    print('地面の高さ 中央 %.2f m（5〜95%% %.2f〜%.2f）' % (np.nanmedian(ground), *np.nanpercentile(ground, [5, 95])))
    np.savez(sys.argv[2], xyz=p[:, :3], intensity=p[:, 3], above=above.astype(np.float32))


if __name__ == '__main__':
    main()
