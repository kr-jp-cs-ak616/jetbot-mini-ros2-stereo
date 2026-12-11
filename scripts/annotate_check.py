#!/usr/bin/env python3
"""Draw what nano_autonomy's stereo corridor check sees on one stereo pair (no ROS, no motors).

    python3 scripts/annotate_check.py left.jpg right.jpg infos.json out.jpg [--note TEXT]

infos.json: {"left": {k, d, r, p, size}, "right": {...}} as CameraInfo gives them.
Output: rectified left image with the corridor floor strip (green to the check distance),
standing points inside the corridor (red: the ones that make 'blocked'), standing points
outside it (yellow), floor points (blue dots), and the result text; disparity beside it.
"""

import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'src/jetbot_stereo'))
import nano_autonomy as na  # noqa: E402
import stereo_obstacle as so  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('left'); ap.add_argument('right'); ap.add_argument('infos'); ap.add_argument('out')
    ap.add_argument('--note', default='')
    ap.add_argument('--check-distance', type=float, default=.5)
    ap.add_argument('--camera-height', type=float, default=.094)
    ap.add_argument('--pitch', type=float, default=so.DEFAULT_PITCH_DEG)
    a = ap.parse_args()
    infos = json.loads(Path(a.infos).read_text())
    size = tuple(infos['left']['size'])
    rect = na.Rectifier(cv2, infos, size)
    color = rect('left', cv2.imread(a.left))
    gray_r = rect('right', cv2.imread(a.right, cv2.IMREAD_GRAYSCALE))
    geom = so.stereo_geometry(infos['left']['p'], infos['right']['p'], np.eye(3).ravel())
    checker = so.StereoObstacle(geom, a.camera_height, a.pitch)
    raw = checker.disparity(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), gray_r)
    blobs = []
    disp = so.ground_connected(raw, geom, a.camera_height, a.pitch, info=blobs)
    xyz, rows, cols = so.points_from_disparity(disp, geom)
    offset = geom['baseline'] / 2
    result = na.assess(xyz, a.camera_height, offset, a.check_distance, a.pitch)

    lvl = so.level_points(xyz, a.pitch)
    height, _ = so.floor_heights(lvl, a.camera_height)
    lateral, depth = lvl[:, 0] - offset, lvl[:, 2]
    inside = (np.abs(lateral) <= so.CORRIDOR_HALF_WIDTH_M) & (depth > .05)
    standing = (height >= so.OBSTACLE_MIN_HEIGHT_M) & (height <= so.OBSTACLE_MAX_HEIGHT_M)
    kept = depth >= na.MIN_DEPTH_M
    floor = np.abs(height) <= so.FLOOR_TOLERANCE_M
    k = 1 / so.SCALE
    out = color.copy()
    for mask, bgr, r in ((floor & inside & kept, (255, 120, 0), 1), (standing & ~inside & kept, (0, 220, 255), 1),
                         (standing & inside & kept & (depth <= a.check_distance), (0, 0, 255), 2),
                         (standing & inside & ~kept, (180, 180, 180), 1)):
        for y, x in zip(rows[mask][::2], cols[mask][::2]):
            cv2.circle(out, (int(x * k), int(y * k)), r, bgr, -1)
    # obstacle blobs dropped because they do not reach the floor line (magenta, floor row tick)
    dropped = np.isfinite(raw) & ~np.isfinite(disp)
    for y, x in zip(*np.nonzero(dropped)):
        cv2.circle(out, (int(x * k), int(y * k)), 1, (255, 0, 255), -1)
    for b in blobs:
        if not b['grounded'] and b['pixels'] >= 5:
            x = int(b['col'] * k)
            cv2.line(out, (x - 6, int(b['floor_row'] * k)), (x + 6, int(b['floor_row'] * k)), (255, 0, 255), 2)
    # corridor strip on the floor, nearest floor to check distance
    p = np.asarray(infos['left']['p'], float).reshape(3, 4)
    c, s = math.cos(math.radians(a.pitch)), math.sin(math.radians(a.pitch))

    def project(x, z):
        y = a.camera_height
        cam = np.array([x, y * c - z * s, y * s + z * c])
        return int(p[0, 0] * cam[0] / cam[2] + p[0, 2]), int(p[1, 1] * cam[1] / cam[2] + p[1, 2])
    w = so.CORRIDOR_HALF_WIDTH_M
    poly = np.array([project(offset - w, .25), project(offset + w, .25),
                     project(offset + w, a.check_distance), project(offset - w, a.check_distance)])
    cv2.polylines(out, [poly], True, (0, 255, 0), 2)
    text = ['%s  clearance %s  standing-in-corridor %s' % (result['state'],
            '-' if result.get('clearance_m') is None else '%.2f m' % result['clearance_m'], result.get('obstacle_points')),
            'red: blocks (3-30 cm high, in corridor, <= %.2f m)  yellow: outside corridor' % a.check_distance,
            'blue: floor   grey: dropped (< %.2f m)   green: corridor to %.2f m' % (na.MIN_DEPTH_M, a.check_distance),
            'magenta: floating blobs dropped (%d), tick = floor line for their depth'
            % sum(1 for b in blobs if not b['grounded'] and b['pixels'] >= 5)]
    if a.note:
        text.insert(0, a.note)
    for i, t in enumerate(text):
        cv2.putText(out, t, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 0), 3)
        cv2.putText(out, t, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1)
    d = np.nan_to_num(np.asarray(disp, float))
    d = cv2.applyColorMap(np.clip(d / max(d.max(), 1) * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)
    d = cv2.resize(d, (out.shape[1], out.shape[0]), interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(a.out, np.hstack((out, d)))
    result['floating_blobs'] = sum(1 for b in blobs if not b['grounded'] and b['pixels'] >= 5)
    print(json.dumps({k2: v for k2, v in result.items() if k2 != 'floor_fitted'}))


if __name__ == '__main__':
    main()
