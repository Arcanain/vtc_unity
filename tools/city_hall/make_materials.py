#!/usr/bin/env python3
"""Cut seamless material pictures out of the sharp frames (no people, no plates in the chosen parts).

Usage: make_materials.py FRAMES_DIR OUT_DIR
Each material covers SIZE metres; the sizes are estimates against the robot's wheel (0.21 m).
"""
from pathlib import Path
import sys

import cv2
import numpy as np

frames, out = Path(sys.argv[1]), Path(sys.argv[2])
WHITE = {'b_0720': ('b_0632', (200, 500, 500, 700)), 'a_0732': ('a_0732', (150, 200, 300, 330)),
         'a_0760': ('a_0732', (150, 200, 300, 330)), 'a_0620': ('a_0732', (150, 200, 300, 330)),
         'b_0648': ('b_0632', (200, 500, 500, 700))}  # part of the white wall: x0 y0 x1 y1



TINT = 0.45  # [-] share of the blue tint to take out; all of it makes the concrete look red


def load(name):
    """Frame with the blue tint of the shade taken out, judged by the white wall."""
    ref, (x0, y0, x1, y1) = WHITE[name]
    wall = cv2.imread(str(frames / (ref + '.png')))[y0:y1, x0:x1].reshape(-1, 3).astype(float)
    wall = np.median(wall, 0)
    return np.clip(cv2.imread(str(frames / (name + '.png'))) * ((wall.mean() / wall) ** TINT), 0, 255).astype(np.uint8)


def flat(image, sigma):
    """Take out slow light changes so that repeats do not show."""
    i = image.astype(np.float32)
    return np.clip(i - cv2.GaussianBlur(i, (0, 0), sigma, borderType=cv2.BORDER_REFLECT) + i.reshape(-1, 3).mean(0), 0, 255).astype(np.uint8)


def mirror(image):
    return np.vstack([np.hstack([image, image[:, ::-1]]), np.hstack([image[::-1], image[::-1, ::-1]])])


def crop(name, x0, y0, x1, y1, size, sigma):
    return mirror(flat(cv2.resize(load(name)[y0:y1, x0:x1], size, interpolation=cv2.INTER_AREA), sigma))


corners = np.float32([(213, 1153), (805, 1117), (1005, 1660), (188, 1745)])  # 4 x 4 tiles
turn = cv2.getPerspectiveTransform(corners, np.float32([(0, 0), (1024, 0), (1024, 1024), (0, 1024)]))
result = {
    'tile': (flat(cv2.warpPerspective(load('b_0720'), turn, (1024, 1024)), 260), 0.8),
    'concrete': (crop('a_0620', 430, 1190, 780, 1560, (512, 512), 400), 1.6),
    'asphalt': (crop('a_0732', 420, 1560, 1060, 1900, (512, 272), 90), 1.6),
    'pebble': (crop('a_0760', 120, 1450, 980, 1900, (512, 268), 90), 1.6),
    'hedge': (crop('b_0648', 60, 500, 780, 735, (512, 160), 120), 3.0)}
show = []
for name, (image, size) in result.items():
    cv2.imwrite(str(out / (name + '.png')), image)
    print(name, image.shape[:2], '幅 %.1f m' % size, '平均色 RGB', image.reshape(-1, 3).mean(0)[::-1].round())
    twice = np.tile(image, (2, 2, 1))
    show.append(cv2.resize(twice, (460, int(460 * twice.shape[0] / twice.shape[1])))[:460])
show = [cv2.copyMakeBorder(k, 0, 460 - k.shape[0], 0, 6, cv2.BORDER_CONSTANT) for k in show]
cv2.imwrite(str(out / 'sheet.jpg'), np.hstack(show))
