#!/usr/bin/env python3
"""Paint the ground of the city hall: real materials per zone, road markings from the cloud's intensity.

Usage: make_ground_texture.py BUILDING_POINTS_NPZ MATERIALS_DIR OUT_DIR
"""
from pathlib import Path
import sys

import cv2
import numpy as np

AREA = (-100.0, 35.0, -45.0, 30.0)   # [m] same as build_city_hall.py
CELL, MARK_CELL = 0.02, 0.05         # [m]
NORTH_SLOPE, EAST_SLOPE = 0.0095, -0.0056
SIZES = {'tile': 0.8, 'concrete': 1.6, 'asphalt': 1.6, 'pebble': 1.6}  # [m] width of each picture
SLAB = 1.8                           # [m] length of the concrete slabs, estimated from the video
TACTILE = (3.85, 4.15)               # [m] yellow guide bars, estimated from the video
WHITE, YELLOW = (222, 224, 224), (70, 165, 205)
MARK = (22.0, 55.0)                  # [-] intensity above the floor where paint starts and is full

shape = (int(round((AREA[3] - AREA[2]) / CELL)), int(round((AREA[1] - AREA[0]) / CELL)))
u = (AREA[0] + CELL * (np.arange(shape[1]) + 0.5)).astype(np.float32)[None]
v = (AREA[2] + CELL * (np.arange(shape[0]) + 0.5)).astype(np.float32)[:, None]
t, s = v - NORTH_SLOPE * u, u - EAST_SLOPE * v


def material(name):
    m = cv2.imread(str(Path(sys.argv[2]) / (name + '.png')))
    wide = int(round(SIZES[name] / CELL))
    m = cv2.resize(m, (wide, int(round(wide * m.shape[0] / m.shape[1]))), interpolation=cv2.INTER_AREA)
    return m[np.arange(shape[0])[:, None] % m.shape[0], np.arange(shape[1])[None] % m.shape[1]]


image = material('asphalt')
pebble = (s > 1.9) & (s < 4.9) & (v < 6.0)
image[pebble] = material('pebble')[pebble]
concrete = (t > 4.45) & (t < 5.6) & (u < -11.5)
image[concrete] = material('concrete')[concrete]
image[concrete & ((u % SLAB < 0.02) | (np.abs(t - 4.46) < 0.02))] = (45, 48, 46)
image[(t > 5.5) & (t < 5.62) & (u < -11.5)] = (150, 152, 150)
tile = (t > 1.4) & (t < 4.45) & (u < 1.0) & (u > -77.5)
image[tile] = material('tile')[tile]
guide = (s > TACTILE[0]) & (s < TACTILE[1]) & (v < 4.5) & ((s - TACTILE[0]) % 0.075 < 0.035) & (v % 0.3 > 0.02)
image[guide] = YELLOW

data = np.load(sys.argv[1])
p, c = data['p'], data['intensity']
ok = np.abs(p[:, 2]) < 0.4
p, c = p[ok], c[ok]
m = (int(round((AREA[3] - AREA[2]) / MARK_CELL)), int(round((AREA[1] - AREA[0]) / MARK_CELL)))
k = np.clip(((p[:, 1] - AREA[2]) / MARK_CELL).astype(int), 0, m[0] - 1) * m[1] + np.clip(((p[:, 0] - AREA[0]) / MARK_CELL).astype(int), 0, m[1] - 1)
n = np.bincount(k, minlength=m[0] * m[1])
value = (np.bincount(k, c, minlength=len(n)) / np.maximum(n, 1)).reshape(m).astype(np.float32)
# Plants and walls are also bright: keep only places where the ground itself is flat.
high = np.zeros(m, np.uint8)
a = np.load(sys.argv[1])['p']
a = a[(a[:, 2] > 0.12) & (a[:, 2] < 1.5)]
high[np.clip(((a[:, 1] - AREA[2]) / MARK_CELL).astype(int), 0, m[0] - 1), np.clip(((a[:, 0] - AREA[0]) / MARK_CELL).astype(int), 0, m[1] - 1)] = 1
high = cv2.morphologyEx(high, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
high = cv2.dilate(high, np.ones((5, 5), np.uint8))
paint = np.clip((value - MARK[0]) / (MARK[1] - MARK[0]), 0, 1) * (high == 0)
paint = cv2.resize(cv2.GaussianBlur(paint, (0, 0), 0.5), shape[::-1], interpolation=cv2.INTER_LINEAR)
paint[(t > 1.2) & (t < 5.7) & (u < 1.5)] = 0
paint[(u < 0.5) & (t < 1.4)] = 0
paint = np.clip(paint * 1.3, 0, 1)[:, :, None]
image = (image * (1 - paint) + np.array(WHITE) * paint).astype(np.uint8)
out = Path(sys.argv[3])
cv2.imwrite(str(out / 'ground_texture.png'), image[::-1], [cv2.IMWRITE_PNG_COMPRESSION, 1])
np.savez(out / 'ground_texture.npz', image=image[:, :, ::-1], bounds=AREA)
