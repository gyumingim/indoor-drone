"""Print sheets for the floor ArUco grid used by the VIO app (ArucoTracker.java).

DICT_4X4_50, black square 150 mm, centres 500 mm apart, 6 columns. Tag id i -> column i % 6, row i // 6.
Lay tags printed side up, top edge (the label side) pointing "forward" (rows go forward). Tag 0 = origin.
Writes A4 PNGs at 300 dpi (one tag per page, 100 % scale — check the 150 mm square with a ruler) + layout.png.

Run:  python make_tags.py [count]
"""
import os
import sys

import cv2
import numpy as np

TAG_MM, SPACING_MM, COLS, DPI = 150, 500, 6, 300
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def mm(v):
    return int(round(v / 25.4 * DPI))


def main(n):
    os.makedirs(OUT, exist_ok=True)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    W, H = mm(210), mm(297)
    for i in range(n):
        page = np.full((H, W), 255, np.uint8)
        tag = cv2.aruco.generateImageMarker(d, i, mm(TAG_MM))
        x0, y0 = (W - tag.shape[1]) // 2, (H - tag.shape[0]) // 2
        page[y0:y0 + tag.shape[0], x0:x0 + tag.shape[1]] = tag
        col, row = i % COLS, i // COLS
        cv2.putText(page, f"ID {i}  col {col} row {row}  ({col*SPACING_MM/1000:.1f}, fwd {row*SPACING_MM/1000:.1f}) m",
                    (mm(15), y0 - mm(12)), cv2.FONT_HERSHEY_SIMPLEX, 1.6, 0, 3)
        cv2.putText(page, "^ forward (this edge up)  |  black square = 150 mm", (mm(15), y0 + tag.shape[0] + mm(18)),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.4, 0, 3)
        cv2.imwrite(os.path.join(OUT, f"tag_{i:02d}.png"), page)
    rows = (n + COLS - 1) // COLS
    s = 120
    lay = np.full(((rows + 1) * s, (COLS + 1) * s, 3), 255, np.uint8)
    for i in range(n):
        c, r = i % COLS, i // COLS
        cx, cy = (c + 1) * s, (rows - r) * s
        cv2.rectangle(lay, (cx - 18, cy - 18), (cx + 18, cy + 18), (0, 0, 0) if i else (0, 80, 255), -1)
        cv2.putText(lay, str(i), (cx - 14, cy + 45), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
    cv2.putText(lay, "top = forward, 0.5 m grid, tag 0 = origin", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
    cv2.imwrite(os.path.join(OUT, "layout.png"), lay)
    print(f"{n} tags -> {OUT}")


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 12)
