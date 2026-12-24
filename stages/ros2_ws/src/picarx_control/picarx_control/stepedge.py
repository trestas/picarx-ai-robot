"""Find low steps (thresholds) in a camera frame: edges on the floor the lidar misses.

Geometry constants are approximate, for an 820x616 frame, camera pan 0, tilt -5.
Roll comes from the lean of door frames, pitch from a threshold measured with a
ruler (34 cm ahead of the camera); expect distances within about 5 cm.
"""
import math

import cv2
import numpy as np

FOCAL = 813.0               # px
CAMERA_HEIGHT = 0.075       # m above the floor
CAMERA_PITCH = math.radians(2.6)   # downwards
CAMERA_ROLL = math.radians(3.0)    # the picture is turned anticlockwise
CAMERA_X = 0.09             # m ahead of base_link
MAX_RANGE = 0.75            # farther edges are too uncertain
HALF_WIDTH = 0.14
MIN_COVER = 0.08            # m of corridor width an edge must span
# |a - b| / (a + b) of the two sides: thresholds measured 0.45-0.74, floor reflections <= 0.19
MIN_CONTRAST = 0.35
# Lab a/b distance between the sides: a grey-to-yellow floor joint is as bright on
# both sides (contrast 0.05-0.09) but measured 12-15 here; open floor gave no edges
MIN_COLOUR = 11.0


def ground_point(u, v, width=820, height=616):
    """Pixel -> (x forward, y left) on the floor in base_link, or None above the horizon."""
    scale = width / 820.0
    du, dv = u - width / 2, v - height / 2
    c, s = math.cos(CAMERA_ROLL), math.sin(CAMERA_ROLL)
    du, dv = du * c - dv * s, dv * c + du * s  # level the picture
    down = math.atan(dv / (FOCAL * scale)) + CAMERA_PITCH
    if down <= 0.01:
        return None
    x = CAMERA_HEIGHT / math.tan(down)
    return x + CAMERA_X, -du * x / (FOCAL * scale)


def find_edges(image):
    """Long, contrasting, roughly crosswise line segments in the lower half."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    plain = cv2.GaussianBlur(gray, (5, 5), 0).astype(float)
    chroma = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2LAB), (5, 5), 0)[:, :, 1:].astype(float)
    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    gray = cv2.GaussianBlur(gray, (7, 7), 0)
    lines = cv2.HoughLinesP(cv2.Canny(gray, 30, 90), 1, np.pi / 180, 60,
                            minLineLength=80, maxLineGap=12)
    if lines is None:
        return []
    height, width = gray.shape
    found = []
    for x1, y1, x2, y2 in lines.reshape(-1, 4):
        if x2 < x1:
            x1, y1, x2, y2 = x2, y2, x1, y1
        if abs(math.degrees(math.atan2(y2 - y1, x2 - x1))) > 40 or (y1 + y2) / 2 < height / 2 + 20:
            continue
        us = np.linspace(x1, x2, 20).astype(int)
        vs = np.linspace(y1, y2, 20).astype(int)
        over = np.clip(vs - 12, 0, height - 1), np.clip(us, 0, width - 1)
        under = np.clip(vs + 12, 0, height - 1), np.clip(us, 0, width - 1)
        above, below = np.median(plain[over]), np.median(plain[under])
        colour = np.linalg.norm(np.median(chroma[over], axis=0) - np.median(chroma[under], axis=0))
        if abs(above - below) / max(above + below, 1) >= MIN_CONTRAST or colour >= MIN_COLOUR:
            found.append((int(x1), int(y1), int(x2), int(y2)))
    return found


def obstacle_points(segments, scan, width=820, height=616):
    """Floor points (base_link) of edges that the lidar does not explain.

    scan: lidar points as base_link XY. Returns [] unless they span MIN_COVER.
    """
    points = []
    for x1, y1, x2, y2 in segments:
        for f in np.linspace(0, 1, 25):
            g = ground_point(x1 + f * (x2 - x1), y1 + f * (y2 - y1), width, height)
            if g is None or g[0] > MAX_RANGE or abs(g[1]) > HALF_WIDTH:
                continue
            # anything the lidar sees at or before this point, in the same lane?
            lane = scan[(np.abs(scan[:, 1] - g[1]) < 0.04) & (scan[:, 0] > 0.05)]
            if len(lane) and lane[:, 0].min() < g[0] + 0.12:
                continue
            points.append(g)
    if len({round(y / 0.01) for _, y in points}) * 0.01 < MIN_COVER:
        return []
    return points


def to_map(points, pose, spacing=0.05):
    """base_link points -> map points, thinned to one per `spacing` cell."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    cells = {}
    for x, y in points:
        mx, my = pose[0] + c * x - s * y, pose[1] + s * x + c * y
        cells[(round(mx / spacing), round(my / spacing))] = (mx, my)
    return list(cells.values())
