#!/usr/bin/env python3
"""Generate costmap filter masks (map frame == Gazebo world frame, see robot_simulation/scripts/gen_world.py).

  keepout_mask.{pgm,yaml}  trinary; black = keep-out. One no-go zone x[18.5,20.5] y[-1.5,1.5]
                           (painted yellow on the floor in the world).
  speed_mask.{pgm,yaml}    scale; occupancy value v -> speed limit v/100 m/s (SpeedFilter type 2,
                           base 0.0, multiplier 0.01). 0 = no limit. 0.3 m/s zones around the 4 stations.

Usage: gen_masks.py [OUT_DIR]   (default: ../masks next to this script)
"""
import os
import sys

import numpy as np
from PIL import Image

RES = 0.05
ORIGIN = (-5.5, -10.5)          # covers the 30 x 20 m floor with 0.5 m margin
SIZE = (31.0, 21.0)

KEEPOUT = [(18.5, 20.5, -1.5, 1.5)]                   # x0, x1, y0, y1
SLOW_ZONES = [                                        # (x0, x1, y0, y1, speed m/s)
    (-1.5, 1.5, 5.8, 8.2, 0.3),      # pickup_1 (goal 0, 7.2)
    (-1.5, 1.5, -8.2, -5.8, 0.3),    # pickup_2 (goal 0, -7.2)
    (20.6, 23.2, 3.5, 6.5, 0.3),     # drop_1   (goal 22.2, 5)
    (20.6, 23.2, -6.5, -3.5, 0.3),   # drop_2   (goal 22.2, -5)
]


def grid():
    w, h = int(round(SIZE[0] / RES)), int(round(SIZE[1] / RES))
    return np.full((h, w), 255, dtype=np.uint8), w, h


def fill(img, h, x0, x1, y0, y1, value):
    c0, c1 = int((x0 - ORIGIN[0]) / RES), int((x1 - ORIGIN[0]) / RES)
    r0, r1 = int((y0 - ORIGIN[1]) / RES), int((y1 - ORIGIN[1]) / RES)
    img[h - r1:h - r0, c0:c1] = value            # image row 0 = top = max y


def write(out, name, img, mode, occ, free):
    Image.fromarray(img, "L").save(os.path.join(out, name + ".pgm"))
    with open(os.path.join(out, name + ".yaml"), "w") as f:
        f.write(f"image: {name}.pgm\nmode: {mode}\nresolution: {RES}\n"
                f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\nnegate: 0\n"
                f"occupied_thresh: {occ}\nfree_thresh: {free}\n")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "masks")
    os.makedirs(out, exist_ok=True)

    img, w, h = grid()
    for z in KEEPOUT:
        fill(img, h, *z, 0)
    write(out, "keepout_mask", img, "trinary", 0.65, 0.196)

    img, w, h = grid()
    for x0, x1, y0, y1, v in SLOW_ZONES:
        # scale mode: occ = (255 - pix) / 255, value = rint(occ * 100) with thresholds 1.0 / 0.0
        pix = int(round(255 - v * 100 / 100.0 * 255))
        fill(img, h, x0, x1, y0, y1, pix)
    write(out, "speed_mask", img, "scale", 1.0, 0.0)
    print(f"wrote masks to {os.path.normpath(out)} ({w}x{h} @ {RES} m)")


if __name__ == "__main__":
    main()
