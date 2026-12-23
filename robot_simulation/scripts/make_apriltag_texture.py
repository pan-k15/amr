#!/usr/bin/env python3
"""Render an AprilTag (default tag36h11, id 0) to a PNG texture using the system libapriltag.

The PNG includes the 1-cell white quiet zone the family defines (10x10 cells for tag36h11),
upscaled with nearest-neighbour so Gazebo's texture filtering keeps edges sharp.
Black-square edge = 8/10 of the plane the texture is applied to.

Usage: make_apriltag_texture.py OUT.png [--id 0] [--px-per-cell 64]
"""
import argparse
import ctypes
import ctypes.util
import glob
import os

import numpy as np
from PIL import Image


class ImageU8(ctypes.Structure):
    _fields_ = [("width", ctypes.c_int32), ("height", ctypes.c_int32),
                ("stride", ctypes.c_int32), ("buf", ctypes.POINTER(ctypes.c_uint8))]


def load_lib():
    candidates = [ctypes.util.find_library("apriltag")]
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        candidates += glob.glob(os.path.join(prefix, "lib", "**", "libapriltag.so*"), recursive=True)
    for c in candidates:
        if c:
            try:
                return ctypes.CDLL(c)
            except OSError:
                pass
    raise SystemExit("libapriltag not found (install ros-jazzy-apriltag and source ROS)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--px-per-cell", type=int, default=64)
    a = ap.parse_args()
    lib = load_lib()
    lib.tag36h11_create.restype = ctypes.c_void_p
    lib.apriltag_to_image.restype = ctypes.POINTER(ImageU8)
    lib.apriltag_to_image.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    fam = lib.tag36h11_create()
    im = lib.apriltag_to_image(fam, a.id).contents
    arr = np.ctypeslib.as_array(im.buf, shape=(im.height, im.stride))[:, :im.width].copy()
    big = np.kron(arr, np.ones((a.px_per_cell, a.px_per_cell), dtype=np.uint8))
    Image.fromarray(big, "L").convert("RGB").save(a.out)
    print(f"wrote {a.out}: tag36h11 id {a.id}, {im.width}x{im.height} cells, {big.shape[1]}px")


if __name__ == "__main__":
    main()
