#!/usr/bin/env python3
"""Save the sharpest frame of each given moment of a video, at full size.

Usage: sharp_frames.py VIDEO OUT_PREFIX SECOND...   (looks 1 s to each side)
"""
import sys

import cv2

cap = cv2.VideoCapture(sys.argv[1])
fps = cap.get(cv2.CAP_PROP_FPS)
for t in map(float, sys.argv[3:]):
    cap.set(cv2.CAP_PROP_POS_FRAMES, int((t - 1) * fps))
    best = (0, None)
    for _ in range(int(2 * fps)):
        ok, image = cap.read()
        if not ok:
            break
        g = cv2.cvtColor(image[image.shape[0] // 2:], cv2.COLOR_BGR2GRAY)
        s = cv2.Laplacian(g, cv2.CV_32F).var()
        if s > best[0]:
            best = (s, image)
    cv2.imwrite('%s_%04d.png' % (sys.argv[2], t), best[1])
    print('%s_%04d 鮮明さ %.0f' % (sys.argv[2], t, best[0]))
