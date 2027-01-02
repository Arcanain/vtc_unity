#!/usr/bin/env python3
"""Build the north and east sides of the city hall as a mesh from measured sizes and the cloud.

Usage: build_city_hall.py BUILDING_POINTS_NPZ OUT_DIR
Writes city_hall.obj/.mtl (x east along the wall, y north, z up; metres; building axes of building_views.py),
and mesh.npz (quads, material per quad) for preview_city_hall.py and check_city_hall.py.
Flat parts are boxes with the sizes measured by measure_building.py. Hedges and ground follow the points.
"""
import gzip
from pathlib import Path
import sys

import numpy as np
from scipy import ndimage

NORTH_SLOPE = 0.0095    # [-] the north wall against the u axis (0.54 deg)
EAST_SLOPE = -0.0056    # [-] the east wall against the v axis (0.32 deg)
COLUMN_PITCH = 7.2      # [m]
COLUMN_FIRST = -4.13    # [m] centre of the easternmost column
SOUTH_COLUMN_FIRST = -3.6   # [m] the same on the south side
COLUMN_WIDTH = 1.05     # [m]
AREA = (-100.0, 35.0, -45.0, 30.0)  # [m] u0, u1, v0, v1
GROUND_CELL = 0.25      # [m]
PLANT_CELL = 0.1        # [m]
TILE = 1.0              # [m] largest side of a quad
MATERIALS = {  # colour for the preview, sRGB
    'white_wall': (226, 229, 234), 'soffit': (205, 208, 212), 'glass': (58, 72, 84), 'frame': (40, 42, 46),
    'hedge': (62, 92, 48), 'canopy': (214, 217, 220), 'post': (236, 238, 240), 'rail': (168, 172, 176),
    'ground': (110, 110, 112), 'tree': (70, 100, 52)}
# Plants: box in u, v and the heights that count as the plant.
HEDGES = [(-47.6, 0.6, 3.9, 5.6), (0.9, 2.6, -34.0, 5.2), (-48.0, -17.0, 5.6, 9.3)]
RAIL_V = 4.4            # [m] handrail in front of the north hedge; one bar, height from the video
HEDGE_Z = (0.3, 1.6)    # [m]

quads, kinds = [], []
NORTH_POSTS, EAST_POSTS = [], []  # found in the cloud


def quad(a, b, c, d, kind):
    """Add a flat four-cornered face, split so that no side is longer than TILE."""
    a, b, c, d = (np.asarray(k, float) for k in (a, b, c, d))
    n = max(1, int(np.ceil(np.linalg.norm(b - a) / TILE)))
    m = max(1, int(np.ceil(np.linalg.norm(d - a) / TILE)))
    at = lambda i, j: a + (b - a) * i / n + (d - a) * j / m + (a - b + c - d) * i * j / (n * m)  # noqa: E731
    for i in range(n):
        for j in range(m):
            quads.append((at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)))
            kinds.append(kind)


def box(u0, u1, v0, v1, z0, z1, kind, lean='north', under=None):
    def w(u, v, z):
        return (u, v + NORTH_SLOPE * u, z) if lean == 'north' else (u + EAST_SLOPE * v, v, z)
    p = [w(u, v, z) for z in (z0, z1) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]
    for f in ((0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7), (4, 5, 6, 7)):
        quad(*(p[k] for k in f), kind)
    quad(p[0], p[3], p[2], p[1], under or kind)


def post(u, v, radius, z0, z1, kind, sides=12):
    a = np.linspace(0, 2 * np.pi, sides + 1)
    x, y = u + radius * np.cos(a), v + radius * np.sin(a)
    for i in range(sides):
        quad((x[i], y[i], z0), (x[i + 1], y[i + 1], z0), (x[i + 1], y[i + 1], z1), (x[i], y[i], z1), kind)


def north_side():
    wall = 1.48
    box(-77.5, -14.9, wall - 0.3, wall, 0, 0.95, 'white_wall')            # low wall under the windows
    box(-77.5, -14.9, wall - 0.35, wall - 0.25, 0.95, 3.8, 'glass')
    for u in np.arange(-77.5, -14.9, COLUMN_PITCH / 4):                   # window frames
        box(u - 0.03, u + 0.03, wall - 0.27, wall - 0.2, 0.95, 3.8, 'frame')
    box(-14.9, -12.2, wall - 1.9, wall - 1.8, 0, 3.3, 'glass')            # side entrance
    box(-14.9, -12.2, wall - 0.3, wall, 3.3, 3.8, 'white_wall')
    box(-12.2, -0.25, wall - 0.3, wall, 0, 8.5, 'white_wall')             # blind wall at the corner
    for u, z in ((-9.1, 0.9), (-2.8, 0.9), (-9.1, 5.9)):
        box(u - 0.4, u + 0.4, wall - 0.05, wall + 0.01, z, z + 2.5, 'glass')
    box(-90.0, -79.8, wall - 0.3, wall, 0, 3.8, 'white_wall')
    box(-95.0, -0.25, wall, 2.99, 3.8, 3.95, 'white_wall', under='soffit')  # floor of the balcony
    box(-95.0, -0.25, 2.85, 2.99, 3.8, 5.2, 'white_wall')                 # balcony front
    box(-95.0, -12.2, wall - 0.35, wall - 0.25, 3.95, 8.5, 'glass')
    box(-95.0, 0.9, wall - 0.3, 3.0, 8.5, 10.0, 'white_wall', under='soffit')
    box(-95.0, -0.25, -28.0, wall - 0.3, 8.5, 10.0, 'white_wall', under='soffit')
    for k in range(11):
        u = COLUMN_FIRST - COLUMN_PITCH * k
        box(u - COLUMN_WIDTH / 2, u + COLUMN_WIDTH / 2, 2.0, 3.0, 0, 8.5, 'white_wall')
    box(-1.45, 0.85, 2.05, 3.1, 0, 8.5, 'white_wall')                     # thick corner column


def handrail():
    for u0, u1 in ((-46.6, -15.6), (-11.3, -0.2)):
        box(u0, u1, RAIL_V - 0.02, RAIL_V + 0.02, 0.73, 0.77, 'rail')
        for u in np.arange(u0, u1, 2.0):
            post(u, RAIL_V + NORTH_SLOPE * u, 0.02, 0, 0.75, 'rail', 6)


def east_side():
    face = -0.275
    for v0, v1 in ((-28.9, -21.3), (-18.5, -14.15), (-13.3, 1.45)):
        box(face - 0.3, face, v0, v1, 0, 8.8, 'white_wall', 'east')
    for v0, v1 in ((-21.3, -18.5), (-14.15, -13.3)):                      # tall windows
        box(face - 0.3, face - 0.2, v0, v1, 0.3, 8.8, 'glass', 'east')
        box(face - 0.3, face, v0, v1, 0, 0.3, 'white_wall', 'east')
        box(face - 0.22, face - 0.05, v0, v1, 3.6, 5.3, 'frame', 'east')
    box(face - 0.3, face + 1.1, -28.9, 3.0, 8.8, 10.0, 'white_wall', 'east', under='soffit')


def south_side():
    """The side to the square. The robot does not pass here, so this is for the looks; within about 0.1 m."""
    wall, front = -56.5, -59.05
    box(-93.9, 0.1, wall - 0.1, wall, 0, 8.5, 'glass')
    box(-95.0, 1.4, front, wall, 3.8, 3.95, 'white_wall', under='soffit')
    box(-95.0, 1.4, front, front + 0.14, 3.8, 5.2, 'white_wall')
    box(-95.0, 1.4, front, wall + 0.3, 8.5, 10.0, 'white_wall', under='soffit')
    for k in range(13):
        u = SOUTH_COLUMN_FIRST - COLUMN_PITCH * k
        box(u - COLUMN_WIDTH / 2, u + COLUMN_WIDTH / 2, front, front + 1.05, 0, 8.5, 'white_wall')
    for u0, u1 in ((-95.0, -92.4), (-1.0, 1.4)):
        box(u0, u1, front, front + 1.05, 0, 8.5, 'white_wall')


def far_side():
    """Plain walls that close the building where the robot does not pass. Positions within about 0.5 m."""
    box(-94.6, -94.3, -56.5, 1.1, 0, 10.0, 'white_wall')
    box(-0.575, -0.275, -56.5, -28.9, 0, 10.0, 'white_wall', 'east')
    box(-94.6, -0.25, -56.5, -28.0, 9.8, 10.0, 'white_wall', under='soffit')


def canopies():
    box(-79.7, -47.6, 3.75, 11.5, 2.85, 3.1, 'canopy', under='soffit')
    for u, v in NORTH_POSTS:
        post(u, v, 0.08, 0, 2.85, 'post')
    box(3.2, 11.0, -36.2, 4.9, 3.05, 3.25, 'canopy', 'east', under='soffit')
    for u, v in EAST_POSTS:
        post(u, v, 0.11, 0, 3.05, 'post')
    for v in np.arange(2.35, -34, -3.95):
        box(2.4, 3.3, v - 0.06, v + 0.06, 2.95, 3.15, 'canopy', 'east')


def raster(p, cell, bounds):
    shape = (int(round((bounds[1] - bounds[0]) / cell)), int(round((bounds[3] - bounds[2]) / cell)))
    i = np.clip(((p[:, 0] - bounds[0]) / cell).astype(int), 0, shape[0] - 1)
    j = np.clip(((p[:, 1] - bounds[2]) / cell).astype(int), 0, shape[1] - 1)
    return i * shape[1] + j, shape


def quantile_map(p, cell, bounds, q, least):
    """Height below which the share q of the points of each cell lies; nan where points are few."""
    k, shape = raster(p, cell, bounds)
    order = np.lexsort((p[:, 2], k))
    first = np.r_[0, np.flatnonzero(np.diff(k[order])) + 1]
    size = np.diff(np.r_[first, len(order)])
    out = np.full(shape[0] * shape[1], np.nan)
    ok = size >= least
    out[k[order[first[ok]]]] = p[order[first[ok] + (size[ok] * q).astype(int)], 2]
    return out.reshape(shape)


def fill(height):
    near = ndimage.distance_transform_edt(np.isnan(height), return_distances=False, return_indices=True)
    return height[tuple(near)]


def ground_height(p):
    low = quantile_map(p[p[:, 2] < 1.0], GROUND_CELL, AREA, 0.1, 5)
    u = AREA[0] + GROUND_CELL * (np.arange(low.shape[0]) + 0.5)
    v = AREA[2] + GROUND_CELL * (np.arange(low.shape[1]) + 0.5)
    inside = (u[:, None] < -0.3) & (v[None] < 1.75 + NORTH_SLOPE * u[:, None])
    low[inside] = np.nan
    across = v[None] - NORTH_SLOPE * u[:, None]
    from_column = np.abs((u - COLUMN_FIRST + COLUMN_PITCH / 2) % COLUMN_PITCH - COLUMN_PITCH / 2)
    low[(from_column[:, None] < 0.8) & (across > 1.7) & (across < 3.3) & (u[:, None] < 1.2)] = np.nan
    smooth = ndimage.generic_filter(low, np.nanmedian, 9, mode='nearest') if low.size < 20000 else None
    if smooth is None:  # a coarse median is enough to find cars, kerb gaps and stray returns
        coarse = np.full((low.shape[0] // 8 + 1, low.shape[1] // 8 + 1), np.nan)
        for i in range(coarse.shape[0]):
            for j in range(coarse.shape[1]):
                part = low[8 * i:8 * i + 8, 8 * j:8 * j + 8]
                if np.isfinite(part).sum() > 5:
                    coarse[i, j] = np.nanpercentile(part, 30)
        coarse = ndimage.median_filter(fill(coarse), 5)
        grid = np.meshgrid((np.arange(low.shape[0]) - 3.5) / 8, (np.arange(low.shape[1]) - 3.5) / 8, indexing='ij')
        smooth = ndimage.map_coordinates(coarse, grid, order=1, mode='nearest')
    low[np.abs(low - smooth) > 0.25] = np.nan
    return ndimage.median_filter(fill(low), 5)


def height_faces(height, mask, cell, bounds, kind, floor=None):
    """Turn a height map into quads. With floor, the edge of the mask gets a side wall down to it."""
    u = bounds[0] + cell * (np.arange(height.shape[0]) + 0.5)
    v = bounds[2] + cell * (np.arange(height.shape[1]) + 0.5)
    m = mask[:-1, :-1] & mask[1:, :-1] & mask[1:, 1:] & mask[:-1, 1:]
    for i, j in zip(*np.nonzero(m)):
        quads.append(((u[i], v[j], height[i, j]), (u[i + 1], v[j], height[i + 1, j]),
                      (u[i + 1], v[j + 1], height[i + 1, j + 1]), (u[i], v[j + 1], height[i, j + 1])))
        kinds.append(kind)
    if floor is None:
        return
    pad = np.pad(m, 1)
    for di, dj, a, b in ((-1, 0, (0, 1), (0, 0)), (1, 0, (1, 0), (1, 1)), (0, -1, (0, 0), (1, 0)), (0, 1, (1, 1), (0, 1))):
        for i, j in zip(*np.nonzero(m & ~pad[1 + di:pad.shape[0] - 1 + di, 1 + dj:pad.shape[1] - 1 + dj])):
            (ia, ja), (ib, jb) = (i + a[0], j + a[1]), (i + b[0], j + b[1])
            quads.append(((u[ia], v[ja], floor), (u[ib], v[jb], floor), (u[ib], v[jb], height[ib, jb]), (u[ia], v[ja], height[ia, ja])))
            kinds.append(kind)


def find_posts(p, us, vs, z):
    """Posts stand on a regular grid; move each to the median of the upright points around it."""
    q = p[(p[:, 2] > z[0]) & (p[:, 2] < z[1]) & (p[:, 0] > min(us) - 1) & (p[:, 0] < max(us) + 1)
          & (p[:, 1] > min(vs) - 1) & (p[:, 1] < max(vs) + 1)]
    found = []
    for u in us:
        for v in vs:
            at = np.array([u, v])
            for reach in (0.45, 0.25, 0.25):
                near = q[np.abs(q[:, :2] - at).max(1) < reach, :2]
                if len(near) > 30:
                    at = (near.min(0) + near.max(0)) / 2 if reach < 0.3 else np.median(near, 0)
            found.append((round(at[0], 2), round(at[1], 2), len(near)))
    return [k[:2] for k in found if k[2] > 30]


def strip(q, bounds, along):
    """Outline of a straight hedge at the height of the LiDAR, from its two faces; the top fills in a hidden face."""
    half, across = 0.3, 1 - along
    at = bounds[2 * along] + PLANT_CELL * (np.arange(int(round((bounds[2 * along + 1] - bounds[2 * along]) / PLANT_CELL))) + 0.5)
    low = q[(q[:, 2] > 0.3) & (q[:, 2] < 0.6)]
    edge = np.full((len(at), 2), np.nan)
    for i, c in enumerate(at):
        a = low[np.abs(low[:, along] - c) < half, across]
        b = q[np.abs(q[:, along] - c) < half, across]
        if len(b) < 40 or len(a) < 20:
            continue
        edge[i] = np.percentile(a, (6, 94))
        if edge[i, 1] - edge[i, 0] < 0.45:
            edge[i, 0] = np.percentile(b, 6)
    ok = np.isfinite(edge[:, 0])
    smooth = np.stack([ndimage.median_filter(np.interp(at, at[ok], edge[ok, k]), 15) for k in (0, 1)], 1)
    other = bounds[2 * across] + PLANT_CELL * (np.arange(int(round((bounds[2 * across + 1] - bounds[2 * across]) / PLANT_CELL))) + 0.5)
    mask = ndimage.binary_closing(ok, iterations=4)[:, None] & (other[None] > smooth[:, :1]) & (other[None] < smooth[:, 1:])
    return mask if along == 0 else mask.T


def plants(p):
    posts = np.array(EAST_POSTS + NORTH_POSTS)
    p = p[(p[:, 2] > HEDGE_Z[0]) & (p[:, 2] < HEDGE_Z[1]) & (p[:, 0] > -49) & (p[:, 0] < 3) & (p[:, 1] > -35) & (p[:, 1] < 10)]
    for k in posts:
        p = p[np.hypot(p[:, 0] - k[0], p[:, 1] - k[1]) > 0.3]
    for number, bounds in enumerate(HEDGES):
        ok = (p[:, 0] > bounds[0]) & (p[:, 0] < bounds[1]) & (p[:, 1] > bounds[2]) & (p[:, 1] < bounds[3])
        q = p[ok & (p[:, 2] > HEDGE_Z[0]) & (p[:, 2] < HEDGE_Z[1])]
        top = quantile_map(q, PLANT_CELL, bounds, 0.9, 4)
        mask = ndimage.binary_closing(np.pad(np.isfinite(top), 6), iterations=4)[6:-6, 6:-6]
        mask = ndimage.binary_opening(ndimage.binary_fill_holes(mask), iterations=2)
        if number < 2:  # the two straight hedges
            mask = strip(q, bounds, number)
        label, count = ndimage.label(mask)
        for k in range(1, count + 1):
            if (label == k).sum() * PLANT_CELL ** 2 < 0.8:
                mask[label == k] = False
        height_faces(ndimage.median_filter(fill(top), 3), mask, PLANT_CELL, bounds, 'hedge', floor=-0.3)


def write_unity(path, q, kind, names):
    """Binary (gzip) for CityHallSceneBuilder.cs: int32 parts; per part name, RGB, vertex count, quads of (u, v, z, s, t).

    s, t are texture coordinates: the whole area once for the ground, metres for the rest.
    """
    with gzip.GzipFile(path, 'wb', mtime=0) as f:
        used = [k for k in range(len(names)) if (kind == k).any()]
        f.write(np.array([len(used)], '<i4').tobytes() + np.array(AREA, '<f4').tobytes())
        for k in used:
            p = q[kind == k].reshape(-1, 3)
            if names[k] == 'ground':
                st = np.c_[(p[:, 0] - AREA[0]) / (AREA[1] - AREA[0]), (p[:, 1] - AREA[2]) / (AREA[3] - AREA[2])]
            else:
                st = np.c_[p[:, 0] + p[:, 1], p[:, 2] + 0.5 * p[:, 1]]
            name = names[k].encode()
            f.write(bytes([len(name)]) + name + bytes(MATERIALS[names[k]]) + np.array([len(p)], '<i4').tobytes())
            f.write(np.c_[p, st].astype('<f4').tobytes())


def main():
    p = np.load(sys.argv[1])['p'].astype(float)
    out = Path(sys.argv[2])
    NORTH_POSTS[:] = find_posts(p, -77.45 + 3.706 * np.arange(9), (5.85, 8.95), (1.4, 2.5))
    EAST_POSTS[:] = find_posts(p, (2.25, 6.1), 2.33 - 3.98 * np.arange(9), (1.2, 2.8))
    print('北の屋根の柱', NORTH_POSTS)
    print('東の屋根の柱', EAST_POSTS)
    north_side()
    handrail()
    east_side()
    south_side()
    far_side()
    canopies()
    print('建物 %d 面' % len(quads))
    plants(p)
    print('植物まで %d 面' % len(quads))
    ground = ground_height(p)
    np.save(out / 'ground_height.npy', ground)
    height_faces(ground, np.ones(ground.shape, bool), GROUND_CELL, AREA, 'ground')
    print('地面まで %d 面' % len(quads))
    q = np.array(quads, np.float32)
    names = list(MATERIALS)
    kind = np.array([names.index(k) for k in kinds], np.uint8)
    np.savez(out / 'mesh.npz', quads=q, kind=kind, names=names, colors=np.array([MATERIALS[k] for k in names], np.uint8))
    write_unity(out / 'city_hall.bytes', q, kind, names)
    points, index = np.unique(np.round(q.reshape(-1, 3), 4), axis=0, return_inverse=True)
    index = index.reshape(-1, 4) + 1
    with open(out / 'city_hall.obj', 'w') as f:
        f.write('mtllib city_hall.mtl\n' + ''.join('v %.4f %.4f %.4f\n' % tuple(k) for k in points))
        for k, name in enumerate(names):
            if (kind == k).any():
                f.write('o %s\nusemtl %s\n' % (name, name) + ''.join('f %d %d %d %d\n' % tuple(i) for i in index[kind == k]))
    (out / 'city_hall.mtl').write_text(''.join('newmtl %s\nKd %.3f %.3f %.3f\n' % (k, *(c / 255 for c in v)) for k, v in MATERIALS.items()))


if __name__ == '__main__':
    main()
