#!/usr/bin/env python3
"""Where the lidar scan lies on the map: brute-force pose search around a seed.

    match_scan(grid, scan, seed) -> dict(x, y, yaw, score, inliers, ...)

grid: nav_msgs OccupancyGrid as rosbridge JSON (info + data); scan: LaserScan JSON in a frame
lidar_x_m ahead of the base. Score = mean over scan points of exp(-d^2 / 2 sigma^2), d the
distance to the nearest occupied cell (cv2.distanceTransform), so walls the scan lands on count.
Coarse search (window_m, window_deg) then a fine one around the best.
The pose where the map and the lidar overlap, for the marker to check against (2026-12-16, at
marker 30: lidar match = AMCL within 1 cm; the marker file sits ~7-11 cm behind the map's walls).
"""

import math

import cv2
import numpy as np

SIGMA_M = .05
INLIER_M = .07


def distance_field(grid):
    info = grid['info']
    w, h, res = info['width'], info['height'], info['resolution']
    occ = np.array(grid['data'], np.int16).reshape(h, w) >= 65
    dist = cv2.distanceTransform(np.where(occ, 0, 255).astype(np.uint8), cv2.DIST_L2, 5) * res
    o = info['origin']['position']
    return dist, (o['x'], o['y'], res)


def scan_points(scan, lidar_x_m, stride=2):
    r = np.array([np.nan if v is None else v for v in scan['ranges']], float)
    a = scan['angle_min'] + np.arange(len(r)) * scan['angle_increment']
    ok = np.isfinite(r) & (r > max(scan['range_min'], .12)) & (r < min(scan['range_max'], 6.))
    r, a = r[ok][::stride], a[ok][::stride]
    return np.column_stack((lidar_x_m + r * np.cos(a), r * np.sin(a)))


def _score(dist, origin, pts, xs, ys, yaw):
    ox, oy, res = origin
    c, s = math.cos(yaw), math.sin(yaw)
    px = pts[:, 0] * c - pts[:, 1] * s
    py = pts[:, 0] * s + pts[:, 1] * c
    gx = (px[None, None, :] + xs[:, None, None] - ox) / res
    gy = (py[None, None, :] + ys[None, :, None] - oy) / res
    h, w = dist.shape
    ix, iy = np.floor(gx).astype(int), np.floor(gy).astype(int)
    inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    d = np.where(inside, dist[np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1)], 1.)
    return np.exp(-d ** 2 / (2 * SIGMA_M ** 2)).mean(axis=2), d


def match_scan(grid, scan, seed, lidar_x_m=-.064, window_m=.5, window_deg=20.):
    dist, origin = distance_field(grid)
    pts = scan_points(scan, lidar_x_m)
    best = (-1., None)
    for step_m, step_deg, win_m, win_deg, center in ((.02, 1., window_m, window_deg, seed), (.005, .25, .03, 1.5, None)):
        if center is None:
            center = best[1]
        xs = center[0] + np.arange(-win_m, win_m + 1e-9, step_m)
        ys = center[1] + np.arange(-win_m, win_m + 1e-9, step_m)
        for dyaw in np.arange(-win_deg, win_deg + 1e-9, step_deg):
            yaw = center[2] + math.radians(dyaw)
            sc, _ = _score(dist, origin, pts, xs, ys, yaw)
            i, j = np.unravel_index(np.argmax(sc), sc.shape)
            if sc[i, j] > best[0]:
                best = (float(sc[i, j]), (float(xs[i]), float(ys[j]), yaw))
    x, y, yaw = best[1]
    _, d = _score(dist, origin, pts, np.array([x]), np.array([y]), yaw)
    seed_score, _ = _score(dist, origin, pts, np.array([seed[0]]), np.array([seed[1]]), seed[2])
    return dict(x=x, y=y, yaw=math.atan2(math.sin(yaw), math.cos(yaw)), score=best[0],
                inliers=float((d[0, 0] < INLIER_M).mean()), points=len(pts),
                seed_score=float(seed_score[0, 0]))
