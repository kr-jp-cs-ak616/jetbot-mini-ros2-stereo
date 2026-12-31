#!/usr/bin/env python3
"""Run ON THE NANO: slow stop-and-go driving decided on the robot itself, no PC in the loop.

The Nano looks with its own stereo camera, decides, and drives; Wi-Fi only carries a
status report out. Each step:

1. Stand still until a stereo pair taken after the robot stopped (plus --settle s) is in.
2. Check the corridor ahead (stereo_obstacle.py: SGBM depth with a left-right consistency
   check, fitted floor, +-9 cm corridor, 3-30 cm obstacle blobs that stand on the floor).
   'unknown' (too little depth) counts as blocked.
3. Clear out to --check-distance: one short forward pulse (--forward-pulse s).
   Otherwise one short turn pulse (~10 deg) toward the side with fewer obstacle points,
   keeping the same direction while it stays blocked.
4. Ends on: --duration, battery < --min-battery, stale camera or /jetbot/status, a driver
   fault, or a full turn without finding a clear way. Motors are disabled at the end.

Position comes from nano_localizer.py (/nano/pose_json) and is only reported here.

Dry run is the default: it decides and reports but never enables the motors.
    python3 nano_autonomy.py                 # dry run, live camera
    python3 nano_autonomy.py --execute       # drive
    python3 nano_autonomy.py --replay DIR    # decisions + timing on exported stereo frames
                                             # (rtabmap-export --images: *_left/ *_right/ *_calib/)
Reports /nano/autonomy_status (std_msgs/String JSON) and logs to ~/nano_autonomy_logs.
"""

import argparse
import collections
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
from time import monotonic, sleep

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stereo_obstacle as so  # noqa: E402
try:
    import boundary_walls as bw  # noqa: E402  (copied next to this file on the Nano)
except ImportError:
    from jetbot_stereo import boundary_walls as bw  # noqa: E402

SIDE_REACH_M = 1.0          # obstacle points nearer than this count for the turn side
BLOCKED_SPOT_GAP_S = .8       # camera-blocked 'forward' advice counts once per this (3 -> block_ahead)
MAP_SPOT_COUNT = 3           # map-only blocks of a planned forward step on one spot before it is marked
UNREACHABLE_LOOK_S = 10.       # s of turning to look while the goal is unreachable before giving it up
PEER_FRESH_S = 3.           # peer robot data (/nano/peer_json) older than this is dropped
PEER_REFRESH_S = 3.         # its lidar points are re-applied this often (each costs a replan)
YIELD_LOOK_M = 1.           # our next this much of route ...
YIELD_GAP_M = .5            # ... within this of the peer's remaining route (or body + margin): wait
YIELD_BODY_MARGIN_M = .15   # added to both radii for 'too near the peer itself'
PEER_ROUTE_PAD_M = .09      # the peer's disk grows by this on the route map: with the planner's robot
                            # radius + 6 cm the centres stay ~0.5 m apart (was 0.405: 2026-12-22 16:20
                            # passed 0.348 from a standing TurtleBot's centre and brushed it)
PEER_GOAL_WAIT_S = 180.     # goal too near a standing peer: wait at most this long, then the goal times out
PEER_STILL_S = 4.           # the peer has not moved (5 cm / 10 deg) this long: it stands; route round
PEER_STILL_M = .05          # it at once instead of waiting YIELD_MAX_S (2026-12-21 16:46: waited and
PEER_STILL_DEG = 10.        # detoured 3 times behind a TurtleBot standing on our route)
YIELD_MAX_S = 20.           # waited this long: route round the peer's route band, if there is a way


def peer_still_s(state, now, robots):
    """Seconds the peer robots have all stood where they are (0 when one moved or none)."""
    key = [(r['x'], r['y'], r.get('yaw_deg')) for r in robots]
    last = state.get('peer_still')
    if not key:
        state['peer_still'] = None
        return 0.
    if last is None or len(last[0]) != len(key) or any(
            math.hypot(a[0] - b[0], a[1] - b[1]) > PEER_STILL_M or
            (a[2] is not None and b[2] is not None and abs((a[2] - b[2] + 180) % 360 - 180) > PEER_STILL_DEG)
            for a, b in zip(last[0], key)):
        state['peer_still'] = (key, now)
        return 0.
    return now - last[1]


def route_conflict(route, peer_robots, peer_route, look_m=YIELD_LOOK_M, gap_m=YIELD_GAP_M,
                   own_radius_m=.125):    # ROBOT_RADIUS_M (defined further down)
    """Distance (m, along our route) to where it meets the peer's path or body, else None.
    route: our planned (x, y) points from where we stand."""
    along, prev = 0., None
    for q in route:
        if prev is not None:
            along += math.hypot(q[0] - prev[0], q[1] - prev[1])
            if along > look_m:
                break
        prev = q
        for r in peer_robots:
            near = r.get('radius_m', .22) + own_radius_m + YIELD_BODY_MARGIN_M
            d = math.hypot(q[0] - r['x'], q[1] - r['y'])
            d0 = math.hypot(route[0][0] - r['x'], route[0][1] - r['y'])
            # Already inside (pose error, it came to us): only steps that close in count, so
            # we may still back off it.
            if d <= near and (d0 > near or d < d0 - .01):
                return round(along, 2)
        for p in peer_route:
            if math.hypot(q[0] - p[0], q[1] - p[1]) <= gap_m:
                return round(along, 2)
    return None
MARK_GRID_M = .02           # obstacle points the planner marks: this grid,
MARK_BEYOND_M = .3          # ... out to the check distance + this,
MARK_HALF_WIDTH_M = .35     # ... this far to each side of the centreline
STALE_CAMERA_S = 3.        # no marks this soon after the localizer saw a lagging camera frame
MARK_MAX_STD_M = .15        # ... and only on a pose this good (a mark off by more misleads; was
                            # 0.1: 2026-12-15 06:57:21 the box was seen at std 0.12, not marked, hit)
SEEN_FREE_MARGIN_M = .12   # a mark this much nearer than the floor line seen through it is open floor,
SEEN_FREE_TIMES = 2         # ... this many views running: the mark goes (re-checked, nothing there)
SEEN_FREE_BEARING_DEG = 1.5
MARK_KEEP_S = 600.          # marks outlive the goal this long (06:57: the box marked at 06:20 was
                            # forgotten at the next goal and hit again)
MARK_ONCE_KEEP_S = 20.      # ... but one seen in a single moment only (nothing marked there again
                            # MARK_HELD_AFTER_S or more later) goes after this: feet walking past,
                            # never confirmed moving, stayed 10 minutes on the map (2026-12-21)
MARK_HELD_AFTER_S = 1.      # marked again this long after the first view, within MARK_HELD_NEAR_M:
MARK_HELD_NEAR_M = .05      # ... it stands (kept MARK_KEEP_S)
DEPTH_MARK_REACH_M = 1.     # depth avoidance: standing points this near (forward),
DEPTH_MARK_HALF_M = .5      # ... this far to each side of the centreline,
DEPTH_MARK_GRID_M = .04     # ... on this grid,
DEPTH_MARK_MIN_POINTS = 6   # ... with this many points in a cell, go on the route map every check
                            # (not only when the corridor ahead is blocked): the planner keeps the
                            # robot clear of a box beside the way before a corner reaches it
DEPTH_WALL_SKIP_BASE_M, DEPTH_WALL_SKIP_PER_M = .1, .25   # ... grows with range: 0.35 m at 1 m
DEPTH_WALL_SKIP_M = .15     # ... unless the map already has a wall there (partitions beside the
                            # robot: re-marked off by the pose error they would narrow passages)
PEER_MARK_PAD_M = .2        # camera points within a peer robot's radius + this are that robot (its map
                            # pose was 0.2 m off what our camera saw, 2026-12-21 07:46): not marked,
PEER_TRAIL_S = 30.          # ... and marks where it stood in the last this many seconds come off
SIDE_SPOT_MAX_STD_M = .22  # pose std accepted at a side spot: the robot on the goal hides its marker, so no
                           # fix comes there (2026-12-23 17:22-17:25: 3 min of search turns 8 cm from it)
SIDE_SPOT_M = .6            # a standing robot on our goal: stop this far to its side instead (same facing,
                            # or facing the goal's marker), beside it (2026-12-23: 4 min waiting at M30)
PEER_GOAL_CLEAR_M = .15     # a peer robot (disk + this) over our goal is left off the route map
SEARCH_LOOK_S = 1.2         # still this long before the next search/look turn: the localizer
                            # needs 1 s of steady view for a fix. 2026-12-16 02:48 run: with 0.2 s
                            # settles marker 30 was in view on 6 turns and rejected 'moving' each time
SEARCH_MAX_TURNS = 30       # search turns (pose lost) before the goal is given up: ~2.5 turns
SWIPE_DEG = 10.             # forward pulse yawed this far despite the heading hold: brushed
                            # something with a front corner (06:57:31, 11.5 deg, no bump; normal
                            # pulses peak at 5.4 deg). Was 8: 2026-12-22 four swipes at 8.4-8.9 deg
                            # on open floor (16:43:53 marked a block either side of the nano; the
                            # 99th percentile of 291 forward pulses that day was 8.4 deg)
SWIPE_FAST_DEG = 5.         # ... and this much of it within SWIPE_WINDOW_S: a brush is a kick, a slow
SWIPE_WINDOW_S = .6         # drift past 8 deg over a 6 s pulse is not (2026-12-17 05:29:17, open floor)
SIDE_MIN_LATERAL_M = .09    # outside the robot corridor
SIDE_MAX_LATERAL_M = .6
GROUNDED_HEIGHT_M = .10    # an obstacle must have points this low at its depth
CAMERA_WAIT_S = 30.        # past the 3 s image timeout, wait this long for the capture to come back
MAX_MOVING_FRAMES = 20     # --continuous: non-clear pairs taken while driving forward
MAX_MARK_FRAMES = 40       # pairs kept per run when depth marks went on the route map (web red points)
MAX_BLOCKED_FRAMES = 40    # stereo pairs kept per run when the check says 'blocked'
MIN_DEPTH_M = .38          # nearer depth is mostly false floor matches (see assess)


# ---- perception --------------------------------------------------------------------------
STEREO_MAX_ROW_OFFSET_PX = 4.   # rectified rows of the two cameras must line up (12-08 calibration: 0.14 px)
STEREO_MIN_MATCHES = 20


def stereo_row_offset(cv2, left, right):
    """Median vertical offset (px) of ORB matches between rectified left/right grays.

    Returns (offset_px, matches); offset None when too few consistent matches. 2026-12-10:
    the right camera image sat 43 px (raw) / 50 px (rectified) lower than the left all day,
    SGBM found almost no disparity and stereo stayed 'unknown' in every run.
    """
    orb = cv2.ORB_create(1500)
    k1, d1 = orb.detectAndCompute(left, None)
    k2, d2 = orb.detectAndCompute(right, None)
    if d1 is None or d2 is None:
        return None, 0
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d1, d2)
    dy = np.array([k2[m.trainIdx].pt[1] - k1[m.queryIdx].pt[1] for m in matches])
    dx = np.array([k1[m.queryIdx].pt[0] - k2[m.trainIdx].pt[0] for m in matches])
    if len(dy) < STEREO_MIN_MATCHES:
        return None, len(dy)
    plausible = (dx > -2) & (dx < 200)          # a real match lies left of the left-image point
    dy = dy[plausible]
    if len(dy) < STEREO_MIN_MATCHES:
        return None, len(dy)
    offset = float(np.median(dy))
    agree = int((np.abs(dy - offset) < 3).sum())
    if agree < STEREO_MIN_MATCHES:
        return None, agree
    return offset, agree


def assess(points, camera_height_m, lens_offset_m, check_distance_m, pitch_deg):
    """Corridor result plus a turn hint ('left'/'right'/None) from obstacle points to each side.

    Points nearer than MIN_DEPTH_M are dropped first: on the repetitive floor texture SGBM
    returns false matches just inside its search limit (~0.34 m at half resolution), which
    made 51 of 105 recorded views 'blocked' at 0.34-0.36 m with only floor there.
    Floating points are dropped too: high points (> GROUNDED_HEIGHT_M) at a depth where
    nothing reaches down near the floor. Mismatched background above the partitions
    showed up as 'obstacles' 16 cm up at 0.39 m; real walls and boxes stand on the floor.
    """
    points = np.asarray(points, float).reshape(-1, 3)
    points = points[so.level_points(points, pitch_deg)[:, 2] >= MIN_DEPTH_M]
    points = drop_floating(points, camera_height_m, pitch_deg)
    result = so.corridor_clearance(points, camera_height_m, lens_offset_m, check_distance_m, pitch_deg)
    xyz = so.level_points(points, pitch_deg)
    if len(xyz):
        lateral = xyz[:, 0] - lens_offset_m
        height, _ = so.floor_heights(xyz, camera_height_m)
        standing = ((height >= so.OBSTACLE_MIN_HEIGHT_M) & (height <= so.OBSTACLE_MAX_HEIGHT_M)
                    & (xyz[:, 2] > .05) & (xyz[:, 2] < SIDE_REACH_M))
        left = int((standing & (lateral < -SIDE_MIN_LATERAL_M) & (lateral > -SIDE_MAX_LATERAL_M)).sum())
        right = int((standing & (lateral > SIDE_MIN_LATERAL_M) & (lateral < SIDE_MAX_LATERAL_M)).sum())
    else:
        left = right = 0
    result['side_points'] = [left, right]
    # Standing points near ahead, on a MARK_GRID_M grid (right +, forward): the planner marks
    # them and routes round the obstacle (avoid_obstacle).
    marks = []
    if len(xyz):
        near = standing & (xyz[:, 2] <= check_distance_m + MARK_BEYOND_M) & (np.abs(lateral) <= MARK_HALF_WIDTH_M)
        if near.sum() >= so.MIN_OBSTACLE_POINTS:
            cells = np.unique(np.round(np.stack([lateral[near], xyz[near, 2]], 1) / MARK_GRID_M).astype(int), axis=0)
            marks = [(round(float(a) * MARK_GRID_M, 3), round(float(b) * MARK_GRID_M, 3)) for a, b in cells]
    result['obstacle_xz'] = marks
    depth = []
    if len(xyz):
        near = standing & (xyz[:, 2] <= DEPTH_MARK_REACH_M) & (np.abs(lateral) <= DEPTH_MARK_HALF_M)
        if near.any():
            cells, counts = np.unique(np.round(np.stack([lateral[near], xyz[near, 2]], 1) / DEPTH_MARK_GRID_M)
                                      .astype(int), axis=0, return_counts=True)
            depth = [(round(float(a) * DEPTH_MARK_GRID_M, 3), round(float(b) * DEPTH_MARK_GRID_M, 3))
                     for (a, b), n in zip(cells, counts) if n >= DEPTH_MARK_MIN_POINTS]
    result['depth_xz'] = depth
    hint = None
    if max(left, right) >= so.MIN_OBSTACLE_POINTS and abs(left - right) >= max(20, .2 * max(left, right)):
        hint = 'left' if left < right else 'right'
    result['turn_hint'] = hint
    return result


FLOOR_END_NEAR_M, FLOOR_END_FAR_M, FLOOR_END_STEP_M = .40, 1.0, .02
FLOOR_END_SIGMA = 3.5        # Lab distance (in std of the nearest floor) still counted as floor
FLOOR_END_HALF_WIDTH_M = .12 # corridor checked for the floor's end
FLOOR_END_RUN_M = .2         # non-floor this far on: an object, not tape on the floor
FLOOR_END_MARK_HALF_M = .3   # how far to each side its foot is looked for (marks)
FLOOR_END_MIN_STEP = 3.     # sharpest L step between image rows around the end: a box foot is
                             # an edge (8.8), floor glare/reflection a slow fade (<= 1.3; school
                             # 2026-12-16 02:37, 9 false ends at 0.58-0.60 m)
FLOOR_END_MAP_MARGIN_M = .2  # nearer than the map's wall by this: something not on the map
FLOOR_END_BLOCK_EXTRA_M = .1 # the floor's end blocks only this past the check distance; out to
                             # check + MARK_BEYOND_M it only goes on the route map (home 2026-12-16:
                             # a cabinet 0.66-0.78 m off at +30 deg blocked every way round the box)
DEPTH_MARK_EVERY_S = .4      # depth marks go on the route map at most this often (each new mark
                             # meant a fresh A*: 'rest' 260 ms a check, 2026-12-16 home run)


def floor_end(color, projection, camera_height_m, pitch_deg, lens_offset_m):
    """Where the floor in front stops looking like floor: dict(end_m, marks) or None.

    A plain box has no texture for stereo ('unknown'), and then the map said the way was
    free: the 2026-12-15 06:03 run drove into one. Its face is not floor coloured, so walking
    the corridor from the nearest seen floor (0.40 m, the colour reference) outwards, the
    floor 'ends' at its foot. On 396 recorded views it ended only at walls, partitions, an
    extinguisher or another robot; floor tape ends it for a few cm, hence FLOOR_END_RUN_M.
    marks: (right +, forward) points along the foot that are not floor, for the planner.
    """
    import cv2
    p = np.asarray(projection, float).reshape(3, 4)
    lab = cv2.cvtColor(cv2.GaussianBlur(color, (7, 7), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    h, w = lab.shape[:2]
    c, s_ = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))

    def pixel(x, z):
        cam = (x, camera_height_m * c - z * s_, camera_height_m * s_ + z * c)
        return int(p[0, 0] * cam[0] / cam[2] + p[0, 2]), int(p[1, 1] * cam[1] / cam[2] + p[1, 2])

    def band(z, half):
        u0, v = pixel(lens_offset_m - half, z)
        u1, _ = pixel(lens_offset_m + half, z)
        if not 1 <= v < h - 1:
            return None, u0
        return lab[v - 1:v + 2, max(0, u0):min(w, u1)], u0

    depths = np.arange(FLOOR_END_NEAR_M, FLOOR_END_FAR_M + 1e-9, FLOOR_END_STEP_M)
    ref = [band(z, FLOOR_END_HALF_WIDTH_M)[0] for z in depths[:4]]
    if any(r is None or not r.size for r in ref):
        return None
    ref = np.concatenate([r.reshape(-1, 3) for r in ref])
    mean, std = ref.mean(0), np.maximum(ref.std(0), 3.)

    def floorlike(seg):
        return (np.abs(seg - mean) / std).max(axis=2) <= FLOOR_END_SIGMA

    flags = []
    for z in depths:
        seg, _ = band(z, FLOOR_END_HALF_WIDTH_M)
        flags.append(seg is not None and seg.size and floorlike(seg).mean() >= .5)
    for i, ok in enumerate(flags):
        if not ok and not any(f for f, d in zip(flags[i:], depths[i:]) if d <= depths[i] + FLOOR_END_RUN_M + 1e-9):
            z = float(depths[i])
            # A real foot is an edge; a reflection of a lit wall or window fades in slowly.
            u0, v_near = pixel(lens_offset_m - FLOOR_END_HALF_WIDTH_M, max(FLOOR_END_NEAR_M, z - .08))
            u1, v_far = pixel(lens_offset_m + FLOOR_END_HALF_WIDTH_M, z + .12)
            rows = lab[max(0, v_far):min(h, v_near + 1), max(0, u0):min(w, u1), 0].mean(axis=1)
            if len(rows) < 2 or np.abs(np.diff(rows)).max() < FLOOR_END_MIN_STEP:
                return None
            seg, u0 = band(z, FLOOR_END_MARK_HALF_M)
            marks = []
            if seg is not None and seg.size:
                off = floorlike(seg).mean(axis=0) < .5
                for col in np.nonzero(off)[0]:
                    x = (max(0, u0) + col - p[0, 2]) / p[0, 0] * (camera_height_m * s_ + z * c)
                    marks.append((round(round(float(x - lens_offset_m) / MARK_GRID_M) * MARK_GRID_M, 3),
                                  round(z + .01, 3)))
            return dict(end_m=round(z, 2), marks=sorted(set(marks)))
    return None


FLOOR_LINE_STEP_PX = 4        # image columns sampled for the floor line (full size)
FLOOR_LINE_NEAR_M = .40       # the line is looked for from here (nearest floor seen) upwards
FLOOR_LINE_ABOVE, FLOOR_LINE_BELOW = 6, 4   # rows (half size) compared across a candidate edge
FLOOR_LINE_MIN_STEP = 22.     # Lab difference across it (a and b count double): wall and
                              # partition feet, a box foot; glare fades slowly and stays under
FLOOR_LINE_PERSIST_M = .15    # still unlike the floor this far beyond (not a strip of tape)
FLOOR_LINE_MARGIN_PX = 6      # standing stereo points this far below the line are floor (reflections)
FLOOR_LINE_MIN_POINTS = 2     # line samples in a depth cell before it is marked
FLOOR_LINE_REFLECTION_DARKER = 6.    # a band this much darker (Lab L) than the floor below it,
FLOOR_LINE_REFLECTION_CHROMA = 8.    # ... of the floor's colour (a, b doubled), under another edge: a reflection


def floor_line(color, projection, camera_height_m, pitch_deg, lens_offset_m):
    """Where the floor ends, column by column: [(u, v, right_m, forward_m)] (full-size pixels).

    Walking up each column from the nearest seen floor, the first sharp change of colour that
    lasts is the foot of what stands there: a white partition, a wall's baseboard, a box. The
    floor below it is floor, whatever stereo made of it (2026-12-16 school: reflections and
    baseboards matched 0.6-1 m ahead of where they were).
    """
    import cv2
    p = np.asarray(projection, float).reshape(3, 4)
    small = cv2.resize(color, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    lab[:, :, 1:] *= 2.
    h, w = lab.shape[:2]
    c, s_ = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    fy, cy, fx, cx = p[1, 1] / 2, p[1, 2] / 2, p[0, 0] / 2, p[0, 2] / 2

    def row_of(z):
        return fy * (camera_height_m * c - z * s_) / (camera_height_m * s_ + z * c) + cy

    r1 = int(round(row_of(FLOOR_LINE_NEAR_M)))
    if not FLOOR_LINE_ABOVE < r1 < h:
        return []
    cols = np.arange(2, w - 2, FLOOR_LINE_STEP_PX // 2)
    band = cv2.blur(lab, (5, 1))[:, cols]
    cum = np.concatenate([np.zeros((1, len(cols), 3), np.float32), np.cumsum(band, 0)], 0)
    rs = np.arange(FLOOR_LINE_ABOVE, min(r1, h - FLOOR_LINE_BELOW - 1) + 1)
    above = (cum[rs] - cum[rs - FLOOR_LINE_ABOVE]) / FLOOR_LINE_ABOVE
    below = (cum[rs + FLOOR_LINE_BELOW] - cum[rs]) / FLOOR_LINE_BELOW
    step = np.abs(above - below).max(axis=2)               # (rows, columns)
    found = np.full(len(cols), -1)
    ref = band[max(0, r1 - 2 * FLOOR_LINE_BELOW):r1 + 1].mean(0)    # the near floor, per column
    for i in range(len(cols)):
        over = np.nonzero(step[:, i] >= FLOOR_LINE_MIN_STEP)[0]
        while len(over):
            last = over[-1]                                 # lowest edge row (nearest)
            lo = max(0, last - FLOOR_LINE_ABOVE)
            found[i] = rs[lo + int(np.argmax(step[lo:last + 1, i]))]   # the edge itself
            # A reflection in the glossy floor (2026-12-16: dark furniture mirrored under its
            # own foot) is floor darkened with the floor's colour, ending at the real foot above
            # it: skip the band and take the next edge up.
            # Likewise the far end of such a patch: floor again above the edge.
            higher = over[over < lo - 1]
            b = found[i]
            above = band[max(0, b - FLOOR_LINE_ABOVE):b - 1, i].mean(0)
            if (len(higher) and abs(above[0] - ref[i, 0]) <= FLOOR_LINE_REFLECTION_DARKER
                    and np.abs(above[1:] - ref[i, 1:]).max() <= FLOOR_LINE_REFLECTION_CHROMA):
                over = higher
                continue
            if not len(higher):
                break
            top = rs[higher[-1]]
            if b - top < 3:
                break
            mid, floor = band[top + 1:b - 1, i].mean(0), band[b + 1:b + 1 + FLOOR_LINE_BELOW, i].mean(0)
            if not (floor[0] - mid[0] >= FLOOR_LINE_REFLECTION_DARKER
                    and np.abs(mid[1:] - floor[1:]).max() <= FLOOR_LINE_REFLECTION_CHROMA):
                break
            over = higher
    out = []
    for i, (col, b) in enumerate(zip(cols, found)):
        if b < 0:
            continue
        den = (b - cy) / fy * c + s_
        if den <= 1e-6:
            continue
        t = camera_height_m / den
        z = t * (-(b - cy) / fy * s_ + c)
        top = max(0, min(int(math.floor(row_of(z + FLOOR_LINE_PERSIST_M))), b - 1))
        if np.abs(band[top:b, i].mean(0) - band[b:b + FLOOR_LINE_BELOW, i].mean(0)).max() < FLOOR_LINE_MIN_STEP / 2:
            continue
        out.append((int(col * 2), int(b * 2), round(float(t * (col - cx) / fx - lens_offset_m), 3), round(float(z), 3)))
    return out


def below_floor_line(rows, cols, line, scale=so.SCALE, margin_px=FLOOR_LINE_MARGIN_PX):
    """Mask of stereo pixels (rows, cols at disparity scale) lying under the floor line."""
    if not line or not len(rows):
        return np.zeros(len(rows), bool)
    u = np.array([q[0] for q in line], float) * scale
    v = np.array([q[1] for q in line], float) * scale
    order = np.argsort(u)
    u, v = u[order], v[order]
    near = np.abs(cols[:, None] - u[None, :]).min(axis=1) <= FLOOR_LINE_STEP_PX * scale * 1.5
    limit = np.interp(cols, u, v)
    return near & (rows > limit + margin_px * scale)


def floor_line_cells(line, reach_m=DEPTH_MARK_REACH_M, half_m=DEPTH_MARK_HALF_M, grid_m=DEPTH_MARK_GRID_M):
    """Depth-mark cells (right +, forward) along the floor line within reach."""
    pts = [(x, z) for _, _, x, z in line if MIN_DEPTH_M <= z <= reach_m and abs(x) <= half_m]
    if not pts:
        return []
    cells, counts = np.unique(np.round(np.array(pts) / grid_m).astype(int), axis=0, return_counts=True)
    return [(round(float(a) * grid_m, 3), round(float(b) * grid_m, 3))
            for (a, b), n in zip(cells, counts) if n >= FLOOR_LINE_MIN_POINTS]


def drop_floating(points, camera_height_m, pitch_deg, bin_m=.03, min_grounded=5):
    """Remove high points in depth bins that have no points just above the floor."""
    if not len(points):
        return points
    xyz = so.level_points(points, pitch_deg)
    height, _ = so.floor_heights(xyz, camera_height_m)
    bins = np.floor(xyz[:, 2] / bin_m).astype(int)
    low = (height >= so.OBSTACLE_MIN_HEIGHT_M) & (height <= GROUNDED_HEIGHT_M)
    grounded = set()
    ids, counts = np.unique(bins[low], return_counts=True)
    for b, c in zip(ids, counts):
        if c >= min_grounded:
            grounded.update((b - 1, b, b + 1))
    keep = (height <= GROUNDED_HEIGHT_M) | np.isin(bins, list(grounded))
    return points[keep]


WALL_CORRIDOR_HALF_WIDTH_M = .12   # robot corridor (+-9 cm) plus margin
WALL_BIN_M = .02


def floor_points(walls, projection, rectification, height_m, pitch_deg, step_px=2):
    """Level-frame floor contact points (x right, z forward) along each detected wall's floor line."""
    p = np.asarray(projection, float).reshape(3, 4)
    r = np.asarray(rectification, float).reshape(3, 3)
    c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    camera_to_level = np.array([[1, 0, 0], [0, c, s], [0, -s, c]])
    out = []
    for wall in walls:
        u = np.arange(wall['x0'], wall['x1'] + 1, step_px, dtype=float)
        v = wall['bottom']['m'] * u + wall['bottom']['b']
        rays = (np.column_stack(((u - p[0, 2]) / p[0, 0], (v - p[1, 2]) / p[1, 1], np.ones_like(u))) @ r) @ camera_to_level.T
        ok = rays[:, 1] > .015
        foot = rays[ok] * (height_m / rays[ok, 1:2])
        out.append(foot[:, [0, 2]])
    return np.vstack(out) if out else np.zeros((0, 2))


def wall_marks(points, lens_offset_m, check_distance_m):
    """Wall floor-line points near ahead as obstacle marks (right +, forward), MARK_GRID_M grid."""
    if not len(points):
        return []
    lateral, depth = points[:, 0] - lens_offset_m, points[:, 1]
    near = (depth <= check_distance_m + MARK_BEYOND_M) & (np.abs(lateral) <= MARK_HALF_WIDTH_M)
    cells = np.unique(np.round(np.stack([lateral[near], depth[near]], 1) / MARK_GRID_M).astype(int), axis=0)
    return [(round(float(a) * MARK_GRID_M, 3), round(float(b) * MARK_GRID_M, 3)) for a, b in cells]


def wall_corridor(points, lens_offset_m, check_distance_m, half_width_m=WALL_CORRIDOR_HALF_WIDTH_M):
    """Corridor state from wall floor lines: positive evidence only.

    'clear'   - the floor line of a wall spans the whole corridor and is farther than the
                check distance everywhere (nothing can stand in front of it unseen: an object
                in between would hide part of the line)
    'blocked' - some part of a floor line inside the corridor is within the check distance
    'unknown' - the corridor is not fully covered by a floor line (glare, no wall, occlusion)
    """
    if not len(points):
        return dict(state='unknown', clearance_m=None, coverage=0.)
    lateral = points[:, 0] - lens_offset_m
    depth = points[:, 1]
    inside = np.abs(lateral) <= half_width_m
    edges = np.arange(-half_width_m, half_width_m + 1e-9, WALL_BIN_M)
    nearest = np.full(len(edges) - 1, np.inf)
    index = np.clip(np.digitize(lateral[inside], edges) - 1, 0, len(nearest) - 1)
    np.minimum.at(nearest, index, depth[inside])
    covered = np.isfinite(nearest)
    coverage = float(covered.mean())
    clearance = float(nearest[covered].min()) if covered.any() else None
    if clearance is not None and clearance <= check_distance_m:
        state = 'blocked'
    elif coverage == 1.:
        state = 'clear'
    else:
        state = 'unknown'
    return dict(state=state, clearance_m=clearance, coverage=round(coverage, 2))


MAP_MAX_STD_M = .10        # nano pose std (grows with motion since the last marker fix)
MAP_MAX_AGE_S = 1.         # pose report age
MAP_MAX_RANGE_M = 3.       # rays look this far; no surveyed wall within it = clear that far
ROOM_BOUNDS = (-.45, 1.38, -.43, 1.43)   # x0, x1, y0, y1: inside the surveyed partitions
SURVEY_REGIONS = [ROOM_BOUNDS]           # replaced by room_walls.json survey_regions when present


def load_room(path):
    """Walls from room_walls.json: 3d-marker walls plus map2_room walls where 3d-marker has none."""
    global SURVEY_REGIONS
    data = json.loads(Path(path).read_text())
    if data.get('survey_regions'):
        SURVEY_REGIONS = [tuple(r) for r in data['survey_regions']]
    return data['walls'] + data.get('map2_walls', []) + obstacle_walls(data)


def obstacle_walls(data, sides=8):
    """Fixed round obstacles (room_walls.json 'obstacles': {kind: [{name, x_m, y_m, radius_m}]})
    as closed polygons, so the map check and the planner treat them like walls.

    2026-12-10 16:13: a fire extinguisher not on the map stood on the planned route to
    marker 24; the robot was blocked at it for 90 s. Extinguishers are inspection targets
    and stay put, so they are kept by name, not folded into the walls.
    """
    segments = []
    for items in (data.get('obstacles') or {}).values():
        for o in items:
            r = o['radius_m'] / math.cos(math.pi / sides)    # polygon around the circle
            ring = [(o['x_m'] + r * math.cos(2 * math.pi * k / sides),
                     o['y_m'] + r * math.sin(2 * math.pi * k / sides)) for k in range(sides)]
            segments += [[list(ring[k]), list(ring[(k + 1) % sides])] for k in range(sides)]
    return segments


def ray_hit(origin, direction, walls, max_range=MAP_MAX_RANGE_M):
    """Distance along a 2D ray to the nearest wall segment, or inf."""
    ox, oy = origin
    dx, dy = direction
    best = math.inf
    for (ax, ay), (bx, by) in walls:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        if 0 < t <= max_range and -1e-9 <= u <= 1 + 1e-9:
            best = min(best, t)
    return best


def map_clearance(pose, walls, heading_offset_rad=0., half_width_m=None):
    """Free distance along the heading (+offset) for a corridor of the robot width, from the
    surveyed walls. inf when a ray meets no wall (outside the survey)."""
    if half_width_m is None:
        half_width_m = MAP_CORRIDOR_HALF_WIDTH_M
    x, y, yaw = pose
    yaw += heading_offset_rad
    return corridor_hit((x, y), (math.cos(yaw), math.sin(yaw)), half_width_m, walls)


def corridor_hit(origin, d, half_width_m, walls, max_range=MAP_MAX_RANGE_M):
    """Distance along d to the nearest wall part inside the corridor |lateral| <= half_width_m.

    Exact for segments: three rays (edges and centre) missed a partition END lying between
    them, and the 2026-12-11 07:19 m23 run drove its side into the north partition's east end
    (path corridor 1.2 m 'free' with the end 0.5 mm inside it). 0 when a wall is already
    inside the corridor beside the origin.
    """
    ox, oy = origin
    n = (-d[1], d[0])
    best = math.inf
    for (ax, ay), (bx, by) in walls:
        a_al, a_la = (ax - ox) * d[0] + (ay - oy) * d[1], (ax - ox) * n[0] + (ay - oy) * n[1]
        b_al, b_la = (bx - ox) * d[0] + (by - oy) * d[1], (bx - ox) * n[0] + (by - oy) * n[1]
        # clip the segment to the lateral band
        t0, t1 = 0., 1.
        dla = b_la - a_la
        if abs(dla) < 1e-12:
            if abs(a_la) > half_width_m:
                continue
        else:
            ta, tb = (-half_width_m - a_la) / dla, (half_width_m - a_la) / dla
            t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
            if t0 > t1:
                continue
        al0 = a_al + (b_al - a_al) * t0
        al1 = a_al + (b_al - a_al) * t1
        if max(al0, al1) < 0:
            continue                       # behind
        near = max(0., min(al0, al1))
        if near <= max_range:
            best = min(best, near)
    return best


MAP_MAX_TURN_S = 3.          # turning since the last marker fix (~85 deg at 0.5 rad/s)
# 0.05/s (~0.4 m per metre at ~0.13 m/s) was ~4x the error seen at re-fixes: 2026-12-10 runs,
# 0.02-0.04 m off after ~0.26 m forward (5 re-fixes). 0.025/s (~0.2 /m) keeps 2x margin and
# lets the planner use ~0.36 m of forward driving between fixes instead of ~0.18 m.
POSE_BASE_STD_M, POSE_STD_PER_FORWARD_S = .03, .025


def driven_since_fix(pulses, now, since_marker_s):
    """(forward_s, turn_s) of the pulses issued since the nano's last marker fix."""
    fix = now - since_marker_s
    forward = turn = 0.
    for start, command, seconds in pulses:
        overlap = max(0., min(start + seconds, now) - max(start, fix))
        if command in ('forward', 'reverse'):
            forward += overlap
        elif command in ('left', 'right'):
            turn += overlap
    return forward, turn


NO_PROGRESS_MIN_M = .3      # driven forward between two marker fixes before progress is judged
NO_PROGRESS_FRACTION = .35  # fixes moved less than this share of it: the robot is held (a box at its
                            # side; 2026-12-16 03:11:53-03:12:45 six 0.4 m steps, fixes moved 3-7 cm)


def no_progress(prev_fix, fix, pulses, speed_mps):
    """(expected_m, moved_m) when forward driving between two fixes (t, x, y) did not move
    the robot, else None."""
    t0, t1 = prev_fix[0], fix[0]
    forward = sum(max(0., min(start + sec, t1) - max(start, t0))
                  for start, command, sec in pulses if command == 'forward')
    expected = forward * speed_mps
    moved = math.hypot(fix[1] - prev_fix[1], fix[2] - prev_fix[2])
    if expected >= NO_PROGRESS_MIN_M and moved < NO_PROGRESS_FRACTION * expected:
        return round(expected, 3), round(moved, 3)
    return None


HINT_STD_M = .2             # a hand-placed pose hint (--pose-hint) starts with this std
HINT_STD_PER_M = .1         # ... growing with the distance driven on it (IMU runs: re-fix corrections
                            # median ~4 cm, straight stretches up to 18 cm)
HINT_BUDGET_M = 2.          # at most this far on the hint; then search for a marker and stop
SPENT_STD_M = 1.
STALE_FIX_S = 120.          # a fix older than this at the start of a run is not used (search first)


class HintPose:
    """Pose from a hand-placed hint, moved by what the localizer measured since then.

    The robot was carried (2026-12-10: to (0.2, 1.85) facing -x, no marker in view); the
    localizer still reports the old fix. The hint takes its place: the first report seen is
    the anchor, and later reports move the hint by the same motion (motor odometry, IMU yaw).
    The std starts at HINT_STD_M and grows HINT_STD_PER_M per metre; the map check subtracts
    2 std. Past HINT_BUDGET_M driven the pose is spent (std SPENT_STD_M): no route, search.
    Camera blocks are not affected. The first marker fix in this run ends hint mode
    (map_pose stops calling this).
    """

    def __init__(self, hint, budget_m=HINT_BUDGET_M, std_m=HINT_STD_M):
        self.hint, self.budget, self.std0 = tuple(hint), budget_m, std_m
        self.anchor = self.last = None
        self.travel = 0.

    def __call__(self, p):
        x, y, yaw = p['x_m'], p['y_m'], math.radians(p['yaw_deg'])
        if self.anchor is None:
            self.anchor = (x, y, yaw)
        else:
            self.travel += math.hypot(x - self.last[0], y - self.last[1])
        self.last = (x, y)
        ax, ay, ayaw = self.anchor
        hx, hy, hyaw = self.hint[0], self.hint[1], math.radians(self.hint[2])
        c, s_ = math.cos(-ayaw), math.sin(-ayaw)
        fx, fy = c * (x - ax) - s_ * (y - ay), s_ * (x - ax) + c * (y - ay)       # in the anchor frame
        c, s_ = math.cos(hyaw), math.sin(hyaw)
        out = dict(p, x_m=round(hx + c * fx - s_ * fy, 3), y_m=round(hy + s_ * fx + c * fy, 3),
                   yaw_deg=round(math.degrees(math.atan2(math.sin(hyaw + yaw - ayaw), math.cos(hyaw + yaw - ayaw))), 1),
                   source='hint', hint_travel_m=round(self.travel, 3))
        if self.travel > self.budget:
            return dict(out, std_m=SPENT_STD_M, source='hint_spent')
        return dict(out, std_m=round(self.std0 + HINT_STD_PER_M * self.travel, 3))


LOOK_MAX_M, LOOK_MAX_OFF_NORMAL_DEG, LOOK_FACING_DEG, LOOK_AGAIN_M = 2.2, 55., 15., .3   # localizer reads to 2.3 m since 2026-12-11 (was 1.8: marker 25 at 1.85-2.0 m never read)


def same_spots(spots, robots, tol_m=.05):
    """The robots stand where spots ((x, y) list, one per robot) says, each within tol_m."""
    return bool(spots) and len(spots) == len(robots) and all(
        math.hypot(a[0] - r['x'], a[1] - r['y']) <= tol_m for a, r in zip(spots, robots))


def side_spots(goal, heading_rad, offset_m=SIDE_SPOT_M):
    """The two spots offset_m to the left and right of goal, across heading_rad."""
    gx, gy = goal
    lx, ly = -math.sin(heading_rad) * offset_m, math.cos(heading_rad) * offset_m
    return [(gx + lx, gy + ly), (gx - lx, gy - ly)]


def pick_side_spot(planner, goal, heading_rad, robots, start, offset_m=SIDE_SPOT_M):
    """A side spot clear of the map's walls and of every robot, the nearer to start first;
    None when both are taken. Robots: dicts with x, y, radius_m."""
    ok = []
    for x, y in side_spots(goal, heading_rad, offset_m):
        if planner.blocked[planner.cell(x, y)]:
            continue
        if any(math.hypot(x - r['x'], y - r['y']) < r.get('radius_m', .22) + ROBOT_RADIUS_M + PEER_ROUTE_PAD_M
               for r in robots):
            continue
        ok.append((math.hypot(x - start[0], y - start[1]), (round(x, 3), round(y, 3))))
    return min(ok)[1] if ok else None


def faced_marker(point, markers, max_off_deg=15., near_m=.4, far_m=1.3):
    """Id of the marker a point goal (x, y, heading deg) looks at: ahead of it within near_m..far_m
    and within max_off_deg of the heading, facing back. Web goals in front of a marker (OLD-M27)
    arrive as points: arrival then waits for that marker in view, as a marker goal does
    (2026-12-17 web patrol: 'reached' M27 on the IMU heading without facing the marker)."""
    if len(point) < 3 or point[2] is None:
        return None
    x, y, h = point[0], point[1], math.radians(point[2])
    best = None
    for mid, mk in markers.items():
        dx, dy = mk['x_m'] - x, mk['y_m'] - y
        dist = math.hypot(dx, dy)
        off = math.degrees(math.atan2(math.sin(math.atan2(dy, dx) - h), math.cos(math.atan2(dy, dx) - h)))
        back = math.degrees(math.atan2(math.sin(math.radians(mk['normal_yaw_deg']) - h - math.pi),
                                       math.cos(math.radians(mk['normal_yaw_deg']) - h - math.pi)))
        if near_m <= dist <= far_m and abs(off) <= max_off_deg and abs(back) <= 45. and (best is None or dist < best[0]):
            best = (dist, mid)
    return best and best[1]


def marker_to_look_at(pose, markers, walls):
    """(marker id, heading error deg) of the nearest marker the camera could read from pose
    (within LOOK_MAX_M, within LOOK_MAX_OFF_NORMAL_DEG of its normal, no surveyed wall in
    between), else None. On the hint the route to marker 23 arrives with the marker to the
    side, so it never came into view (simulated 2026-12-10); turning to it gets a fix."""
    x, y, yaw = pose
    best = None
    for mid, mk in markers.items():
        dx, dy = mk['x_m'] - x, mk['y_m'] - y
        dist = math.hypot(dx, dy)
        if not .2 < dist <= LOOK_MAX_M:
            continue
        normal = math.radians(mk['normal_yaw_deg'])
        off = math.degrees(math.acos(max(-1., min(1., (-dx * math.cos(normal) - dy * math.sin(normal)) / dist))))
        # the marker sits on a wall (two wall copies ~3 cm apart there): stop the ray short of it
        if off > LOOK_MAX_OFF_NORMAL_DEG or ray_hit((x, y), (dx / dist, dy / dist), walls) < dist - .08:
            continue
        bearing = math.atan2(dy, dx)
        err = math.degrees(math.atan2(math.sin(bearing - yaw), math.cos(bearing - yaw)))
        if best is None or dist < best[2]:
            best = (int(mid), err, dist)
    return None if best is None else best[:2]


NEAR_GOAL_M, NEAR_GOAL_MAX_STD_M = .3, .15
STEP_ROOM_MARGIN_M, MIN_STEP_M = .04, .06   # forward step <= route room - margin; shorter: re-aim
GOAL_TIMEOUT_CAP_S = 240.   # per goal: 60 s + 60 s per metre of route, at most this
NARROW_MIN_WALL_M, NARROW_MAX_STD_M = .22, .15
OPEN_MAX_STD_M = .2         # pose std usable on open floor (see pose_std_limit)
RELOOK_MAX_STD_M = .3       # a little past MAP_MAX_STD_M: turn to a readable marker, not a full search turn


def pose_trusted(p, age_s=0., max_std_m=MAP_MAX_STD_M):
    """A marker-based pose within max_std_m, or a hint pose that has budget left."""
    if 'x_m' not in p or age_s > MAP_MAX_AGE_S:
        return False
    if p.get('source') == 'hint':
        return p.get('std_m', 1.) < SPENT_STD_M
    return p.get('std_m', 1.) <= max_std_m


def pose_std_limit(p, goal, walls=None):
    """MAP_MAX_STD_M, or NEAR_GOAL_MAX_STD_M within NEAR_GOAL_M of the goal point.

    2026-12-10 06:25 run: 0.2-0.3 m from the marker-23 viewpoint two forward steps took
    the std past 0.10 m, and each time the robot made a full search turn (~13 s) before
    the goal timed out 23 cm short.
    """
    limit = MAP_MAX_STD_M
    if goal is not None and 'x_m' in (p or {}) and math.hypot(p['x_m'] - goal[0], p['y_m'] - goal[1]) <= NEAR_GOAL_M:
        limit = NEAR_GOAL_MAX_STD_M
    if walls and 'x_m' in (p or {}):
        # Open floor: the walls are far enough that a pose off by 2 std still keeps the
        # robot (GoalPlanner.RADIUS_M) off them. 17:11 m22 run: no marker was readable in
        # the corridor north of the partition and every ~0.4 m the robot spun searching.
        wall = nearest_wall_m((p['x_m'], p['y_m']), walls)
        limit = max(limit, min(OPEN_MAX_STD_M, (wall - ROBOT_RADIUS_M - .03) / 2))
        if wall >= NARROW_MIN_WALL_M:
            # Corridor north of the partition: centre 0.25-0.28 m from the walls, body half
            # width 0.09 m -> 0.16-0.19 m to spare. std 0.15 is reached after ~0.62 m of
            # driving, when re-fixes so far were ~0.15 m off per metre (~0.09 m): 0.06-0.10 m
            # left, and the stereo/wall checks still guard ahead.
            limit = max(limit, NARROW_MAX_STD_M)
    return limit


def depth_messages(disparity, geometry, depth_xz, stamp, Image, CameraInfo, LaserScan):
    """ROS messages for /stereo/depth (32FC1 metres, NaN = none, at stereo SCALE), its
    camera_info, and /nano/obstacle_scan (LaserScan of the depth cells, x forward, ccw +)."""
    g, sc = geometry, so.SCALE
    d = np.asarray(disparity, np.float32)
    depth = np.full(d.shape, np.nan, np.float32)
    ok = np.isfinite(d) & (d > .5)
    depth[ok] = g['fx'] * sc * g['baseline'] / d[ok]
    img = Image()
    img.header.stamp, img.header.frame_id = stamp, 'stereo_left'
    img.height, img.width, img.encoding, img.is_bigendian = d.shape[0], d.shape[1], '32FC1', 0
    img.step, img.data = d.shape[1] * 4, depth.tobytes()
    info = CameraInfo()
    info.header = img.header
    info.height, info.width = d.shape
    info.k = [g['fx'] * sc, 0., g['cx'] * sc, 0., g['fy'] * sc, g['cy'] * sc, 0., 0., 1.]
    info.p = [g['fx'] * sc, 0., g['cx'] * sc, 0., 0., g['fy'] * sc, g['cy'] * sc, 0., 0., 0., 1., 0.]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    scan = LaserScan()
    scan.header = img.header
    half = math.radians(40)
    scan.angle_min, scan.angle_max, scan.angle_increment = -half, half, math.radians(1)
    scan.range_min, scan.range_max = MIN_DEPTH_M, DEPTH_MARK_REACH_M
    n = int(round(2 * half / scan.angle_increment)) + 1
    ranges = [math.inf] * n
    for lat, fwd in depth_xz or ():
        i = int(round((math.atan2(-lat, fwd) + half) / scan.angle_increment))
        if 0 <= i < n:
            ranges[i] = min(ranges[i], math.hypot(lat, fwd))
    scan.ranges = ranges
    return img, info, scan


def depth_color_jpeg(cv2, disparity, geometry, near_m=.3, far_m=2.5):
    """Colour JPEG of the depth (red near, blue far, black none): a few kB, for viewing over
    Wi-Fi (the 32FC1 /stereo/depth is ~300 kB and did not get through to the laptop)."""
    g = geometry
    d = np.asarray(disparity, np.float32)
    ok = np.isfinite(d) & (d > .5)
    depth = np.zeros(d.shape, np.float32)
    depth[ok] = g['fx'] * so.SCALE * g['baseline'] / d[ok]
    level = np.clip((depth - near_m) / (far_m - near_m), 0, 1)
    color = cv2.applyColorMap((255 - level * 255).astype(np.uint8), cv2.COLORMAP_JET)
    color[~ok] = 0
    return cv2.imencode('.jpg', color, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()


# -- moving obstacles (a person walking by, another team's robot): standing points that keep
# their shape but change place between views. They are not put on the route map (a mark would
# stay where the thing was); the robot stands and waits while one is near its next metre.
MOVING_LINK_M = .12         # depth cells this close belong to one object
MOVING_MIN_CELLS = 3        # ... objects of fewer cells are not tracked (noise)
MOVING_MATCH_M = .35        # the same object in the next view: its centre this near
MOVING_MATCH_SPEED = 1.2    # ... plus this times the gap (m/s): the Nano judges ~2 views/s, and a walker
                            # moved 0.3-0.5 m and changed shape between them (2026-12-21: 0 of 7 caught)
MOVING_MATCH_MAX_M = .7
MOVING_CUT_SIZE_RATIO = 3.  # size check for objects cut by the view edge or seen after a gap
MOVING_MATCH_GAP_S = 1.     # ... and the views this close in time
MOVING_FAST_M = .25         # moved this far over the window counts twice toward MOVING_CONFIRM
MOVING_FAST_SPAN_S = .25
MOVING_SIZE_RATIO = 1.5     # ... and its cell count within this factor (a box coming into view grows)
MOVING_WINDOW_S = 1.2       # displacement measured over the last this much
MOVING_MIN_SPAN_S = .35     # ... at least this long
MOVING_MIN_M = .08          # moved this far (map frame) over the window: moving
MOVING_MIN_SPEED = .1       # ... and at least this fast (m/s; 0.2 missed a person crossing slowly
                            # 1 m ahead, 2026-12-18 12:19:38, ~0.1 m/s)
MOVING_CONFIRM_S = .6       # ... or at least 2 such views over this long: the laptop checks only 3
                            # times a second on a slow day (2026-12-21 16:40: no walker caught in 3 runs)
MOVING_CONFIRM = 4          # views running that say 'moving' before it counts (10:17 run, 1254 views
                            # of standing boxes: 0.1 m/s and 3 views made 4 false calls, 4 views none)
MOVING_FOV_EDGE_DEG = 4.    # an object this near the edge of the view is not judged (cut off)
MOVING_HALF_FOV_DEG = 30.   # half the camera's horizontal view
MOVING_KEEP_S = .8          # a moving object not seen again for this long is gone
MOVING_PREDICT_S = 1.       # where it will be: now and this far ahead, for the wait
MOVING_RADIUS_PAD_M = .08   # added to its measured half-size
MOVING_MAX_RAW_STD_M = .15  # moving is judged only on a localizer pose this good (its std counts
                            # turns too; 2026-12-23 15:22:25 a box at std 0.19 'moved' 0.2 m/s
                            # and its marks were cleared, then hit)
MOVING_WAIT_MAX_S = 10.     # waited this long: it does not leave, treat it as standing (mark, route round)

# Something was marked near ahead (kept even after its mark was cleared) and the camera gives no
# range now: short steps, no extension. 2026-12-23 15:23: a box's marks were cleared as 'moving',
# stereo said 'unknown' at 0.2 m, the map said 2.3 m clear: one 8 s pulse into the box.
CAUTION_RANGE_M = 1.        # a mark this near the axle ...
CAUTION_HALF_DEG = 40.      # ... within this of the heading ...
CAUTION_KEEP_S = 120.       # ... made this recently
CAUTION_STEP_M = .12        # ... allows forward steps of at most this
# A view filled by one flat surface while driving forward: pressed against it (no floor, no
# edge in sight). 2026-12-23 15:22:36 / 15:23:09 box face: 8x6 block-mean range 21-58; the
# 519 pairs kept today otherwise >= 80, except a trouser leg in front (60).
# 'short_room' (no room for one step along the route) again and again on one spot: the route
# squeezes between marks the corridor check will not pass. 2026-12-23 16:19:36-16:20:12 fifteen
# short_room / goal_turn rounds beside the boxes, then the goal timed out. After this many
# within SHORT_ROOM_NEAR_M and SHORT_ROOM_WINDOW_S the way ahead is marked and the route replanned
# (the mark is dropped again if it closes every way).
# A check that raised: stand still and go on with the next view; the run ends only if they keep
# coming (2026-12-23 15:40, 15:55, 17:05: one error each ended the whole run).
CHECK_ERROR_MAX = 5
CHECK_ERROR_WINDOW_S = 30.
SHORT_ROOM_REPEATS = 3
SHORT_ROOM_NEAR_M = .15
SHORT_ROOM_WINDOW_S = 60.
FACE_GRID = (8, 6)
FACE_RANGE = 66.            # max - min of the grid's block means (0-255) below this: a face
FACE_VIEWS = 2              # ... in this many left views running ...
FACE_GAP_S = .15            # ... at least this far apart ...
FACE_AFTER_S = .3           # ... from this far into a forward pulse

def cluster_points(points, link_m=MOVING_LINK_M):
    """Groups of (x, y) points (lists of indices), linked when nearer than link_m."""
    n = len(points)
    seen, groups = [False] * n, []
    for i in range(n):
        if seen[i]:
            continue
        seen[i] = True
        stack, group = [i], []
        while stack:
            k = stack.pop()
            group.append(k)
            for j in range(n):
                if not seen[j] and math.hypot(points[j][0] - points[k][0], points[j][1] - points[k][1]) < link_m:
                    seen[j] = True
                    stack.append(j)
        groups.append(group)
    return groups


class MovingTracker:
    """Objects in the depth marks of successive views, tracked on the map; update() says which
    are moving. pose: the body centreline at the lens (centreline_pose); points (right +,
    forward) as depth_xz."""

    def __init__(self):
        self.tracks = []
        self.next_id = 0
        self.frozen = set()     # waited out (MOVING_WAIT_MAX_S): from now on standing

    def update(self, t, pose, points, since=-math.inf):
        """since: views before this (the end of the last turn) are not compared with this one."""
        x, y, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        world = [(x + f * c + r * s_, y + f * s_ - r * c) for r, f in points]
        objects = []
        for g in cluster_points(world):
            if len(g) < MOVING_MIN_CELLS:
                continue
            pts = [world[i] for i in g]
            cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
            bearings = [math.degrees(math.atan2(points[i][0], points[i][1])) for i in g]
            edge = max(abs(b) for b in bearings) > MOVING_HALF_FOV_DEG - MOVING_FOV_EDGE_DEG
            size = max(math.hypot(p[0] - cx, p[1] - cy) for p in pts)
            objects.append(dict(x=cx, y=cy, n=len(g), idx=g, edge=edge, size=size))
        live = [tr for tr in self.tracks if t - tr['hist'][-1][0] <= MOVING_MATCH_GAP_S]
        used = set()
        for o in sorted(objects, key=lambda o: -o['n']):
            best, best_d = None, math.inf
            for tr in live:
                if id(tr) in used:
                    continue
                tt, tx, ty, tn = tr['hist'][-1]
                gap = t - tt
                reach = min(MOVING_MATCH_MAX_M, MOVING_MATCH_M + MOVING_MATCH_SPEED * max(0., gap - .15))
                ratio = MOVING_CUT_SIZE_RATIO if (o['edge'] or tr.get('edge') or gap > .3) else MOVING_SIZE_RATIO
                d = math.hypot(o['x'] - tx, o['y'] - ty)
                if d < min(reach, best_d) and max(o['n'], tn) <= ratio * min(o['n'], tn):
                    best, best_d = tr, d
            if best is None:
                best = dict(id=self.next_id, hist=[], confirm=0, moving=False)
                self.next_id += 1
                self.tracks.append(best)
            used.add(id(best))
            best['hist'].append((t, o['x'], o['y'], o['n']))
            since_k = min(since, t)     # this view is always kept (a view inside the turn's settle
                                        # emptied the history: 15:55:41 IndexError, run stopped)
            kept = [h for h in best['hist'] if t - h[0] <= MOVING_WINDOW_S and h[0] >= since_k]
            if len(kept) < len(best['hist']) and any(h[0] < since_k for h in best['hist']):
                best['confirm'] = 0         # seen before the turn: a fresh start
            best['hist'] = kept
            best['size'], best['idx'], best['seen'], best['edge'] = o['size'], o['idx'], t, o['edge']
            t0, x0, y0, _ = best['hist'][0]
            span = t - t0
            moved = math.hypot(o['x'] - x0, o['y'] - y0)
            if o['edge'] or span < MOVING_MIN_SPAN_S:
                says = None                          # not judged this view
            else:
                says = moved >= MOVING_MIN_M and moved / span >= MOVING_MIN_SPEED
            if says is True and not best['confirm']:
                best['since'] = t
            if says is True:
                # A quick walk is in view ~1 s: a big step counts double (4 views were too slow).
                fast = span >= MOVING_FAST_SPAN_S and moved >= MOVING_FAST_M
                best['confirm'] += 2 if fast else 1
            elif says is False:
                best['confirm'] = 0
            sure = best['confirm'] >= MOVING_CONFIRM or (
                best['confirm'] >= 2 and t - best.get('since', t) >= MOVING_CONFIRM_S)
            best['moving'] = sure and best['id'] not in self.frozen
            best['v'] = ((o['x'] - x0) / span, (o['y'] - y0) / span) if span > 0 else (0., 0.)
        self.tracks = [tr for tr in self.tracks if t - tr['seen'] <= MOVING_KEEP_S + MOVING_MATCH_GAP_S]
        return [tr for tr in self.tracks if tr['moving'] and tr['seen'] == t]

    def moving_now(self, t):
        """Moving objects seen within MOVING_KEEP_S."""
        return [tr for tr in self.tracks if tr['moving'] and t - tr['seen'] <= MOVING_KEEP_S]

    def freeze(self, tracks):
        for tr in tracks:
            self.frozen.add(tr['id'])
            tr['moving'] = False

    @staticmethod
    def as_robots(tracks, ahead_s=MOVING_PREDICT_S):
        """Disks for route_conflict: each object where it is and where it will be."""
        out = []
        for tr in tracks:
            _, x, y, _ = tr['hist'][-1]
            vx, vy = tr.get('v', (0., 0.))
            r = tr.get('size', .1) + MOVING_RADIUS_PAD_M
            out.append(dict(x=x, y=y, radius_m=r))
            out.append(dict(x=x + vx * ahead_s, y=y + vy * ahead_s, radius_m=r))
        return out


def last_turn_end(pulses, t, settle_s=None):
    """End (+ settle_s) of the last left/right pulse that started before t, or -inf."""
    settle_s = TURN_VIEW_SETTLE_S if settle_s is None else settle_s
    for start, kind, seconds in reversed(pulses):
        if start <= t and kind in ('left', 'right'):
            return start + seconds + settle_s
    return -math.inf


def caution_ahead(axle, marks, now, range_m=CAUTION_RANGE_M, half_deg=CAUTION_HALF_DEG,
                  keep_s=CAUTION_KEEP_S):
    """A mark (t, x, y) made within keep_s lies within range_m of the axle (x, y, yaw) and
    half_deg of its heading."""
    x, y, yaw = axle
    for t, mx, my in marks:
        if now - t > keep_s:
            continue
        d = math.hypot(mx - x, my - y)
        a = math.atan2(my - y, mx - x) - yaw
        if d <= range_m and abs(math.degrees(math.atan2(math.sin(a), math.cos(a)))) <= half_deg:
            return True
    return False


def face_spread(gray, grid=FACE_GRID):
    """max - min of the block means of a grey image on a grid (cols, rows)."""
    import cv2
    small = cv2.resize(gray, grid, interpolation=cv2.INTER_AREA).astype(float)
    return float(small.max() - small.min())


def tracker_last(tracker):
    """Time of the newest view the tracker has taken (-inf if none)."""
    return max((tr['seen'] for tr in tracker.tracks), default=-math.inf)


def drop_moving(points, pose, tracks, near_m=MOVING_LINK_M):
    """points (right +, forward) without those within near_m of a moving object's points."""
    if not tracks or not points:
        return points
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    centres = []
    for tr in tracks:
        _, tx, ty, _ = tr['hist'][-1]
        centres.append((tx, ty, tr.get('size', .1) + near_m))
    out = []
    for r, f in points:
        wx, wy = x + f * c + r * s_, y + f * s_ - r * c
        if not any(math.hypot(wx - cx, wy - cy) <= rad for cx, cy, rad in centres):
            out.append((r, f))
    return out


def drop_near_robots(points, pose, robots, pad_m=PEER_MARK_PAD_M):
    """points (right +, forward from pose) without those on another robot (map disks)."""
    if not robots or not points:
        return points
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    out = []
    for r, f in points:
        wx, wy = x + f * c + r * s_, y + f * s_ - r * c
        if not any(math.hypot(wx - b['x'], wy - b['y']) <= b.get('radius_m', .22) + pad_m for b in robots):
            out.append((r, f))
    return out


def depth_off_walls(pose, points, walls, skip_m=DEPTH_WALL_SKIP_M):
    """Depth marks (right +, forward from pose) not within skip_m of a map wall, more far
    out: range and pose error grow with distance (2026-12-17 M30: the white partition foot
    1.1 m ahead marked 0.2-0.35 m in front of the mapped wall)."""
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    return [(lat, fwd) for lat, fwd in points
            if nearest_wall_m((x + fwd * c + lat * s_, y + fwd * s_ - lat * c), walls)
            >= max(skip_m, DEPTH_WALL_SKIP_BASE_M + DEPTH_WALL_SKIP_PER_M * math.hypot(lat, fwd))]


def nearest_wall_m(point, walls):
    """Distance from a point to the nearest wall segment."""
    px, py = point
    best = math.inf
    for (ax, ay), (bx, by) in walls:
        ex, ey = bx - ax, by - ay
        length2 = ex * ex + ey * ey
        t = 0. if length2 == 0 else min(1., max(0., ((px - ax) * ex + (py - ay) * ey) / length2))
        best = min(best, math.hypot(px - ax - t * ex, py - ay - t * ey))
    return best


TURN_VIEW_SETTLE_S = .15   # a pair taken this soon after a turn pulse ends is still smeared
SMEAR_WINDOW_S = .15        # IMU: mean |yaw rate| over this long before a pair arrived ...
SMEAR_DPS = 35.             # ... above this: smeared (2026-12-22 16:15:32 a pair from a turn the pulse
                            # list missed put a blurred partition 1 m off as marks, kept 10 min)


def gyro_smeared(gyro, t, window_s=SMEAR_WINDOW_S, limit_dps=SMEAR_DPS):
    """Mean |yaw rate| (deg/s) over [t - window_s, t] from gyro [(time, |rate|)], and whether
    it is over limit_dps. (None, False) without IMU samples there."""
    rates = [r for tt, r in gyro if t - window_s <= tt <= t]
    if not rates:
        return None, False
    mean = sum(rates) / len(rates)
    return mean, mean > limit_dps


def taken_while_turning(pulses, t, settle_s=TURN_VIEW_SETTLE_S):
    """True when a pair taken at t (this clock) falls in a left/right pulse (+ settle_s)."""
    for start, kind, seconds in reversed(pulses):
        if start > t:
            continue
        if kind in ('left', 'right') and t <= start + seconds + settle_s:
            return True
        if start + seconds + settle_s < t - 5.:
            break
    return False


def map_pose(pose_report, pulses, now, started_at=-math.inf, hint=None):
    """The pose report with a position std that grows with forward driving only.

    nano_localizer grows std_m 0.05 m/s for any motion, turns included, so after a few
    in-place turns the map was never used (2026-12-09 runs: 154 of 219 decisions
    pose_not_trusted while the robot mostly turned on the spot). Turning moves the
    position little but costs heading: past MAP_MAX_TURN_S of turning the pose is not
    used at all.
    """
    p = pose_report or {}
    if 'x_m' not in p or p.get('since_marker_s') is None:
        return p
    if now - p['since_marker_s'] < started_at:
        # Fixed before this run: motion since then (a hand move, another program's turns)
        # is not in pulses, so keep the localizer's own std. With a hint (the robot was
        # carried, --pose-hint) the old fix is wrong: the hint stands in until a marker fix
        # in this run (HintPose).
        if hint is not None:
            return hint(p)
        if now - p['since_marker_s'] < started_at - STALE_FIX_S:
            # 17:22 m22 run started on a 10-min-old fix carried through many turns; marker 25
            # then put the robot ~0.45 m east of it. Look for a marker before using the map.
            return dict(p, std_m=max(p.get('std_m', 1.), SPENT_STD_M), source='stale')
        return p
    forward, turn = driven_since_fix(pulses, now, p['since_marker_s'])
    if turn > MAP_MAX_TURN_S:
        return dict(p, std_m=max(p.get('std_m', 1.), 1.))
    return dict(p, std_m=min(p.get('std_m', 1.), POSE_BASE_STD_M + POSE_STD_PER_FORWARD_S * forward))


def map_corridor(pose_report, walls, check_distance_m, now_age_s=0., max_std_m=MAP_MAX_STD_M):
    """'clear'/'blocked' from the room map with a trusted pose, else 'unknown'."""
    p = pose_report or {}
    if not pose_trusted(p, now_age_s, max_std_m):
        return dict(state='unknown', clearance_m=None, reason='pose_not_trusted')
    if not any(x0 <= p['x_m'] <= x1 and y0 <= p['y_m'] <= y1 for x0, x1, y0, y1 in SURVEY_REGIONS):
        return dict(state='unknown', clearance_m=None, reason='outside_survey')
    lens = (p['x_m'], p['y_m'], math.radians(p['yaw_deg']))
    pose = centreline_pose(lens)
    ahead = map_clearance(pose, walls)
    margin = 2 * p.get('std_m', .05)
    room_m, escape = turn_room(lens, walls, p.get('std_m', .05))   # 1 sigma: planner keeps 3 cm
    turn = dict(turn_room_m=round(room_m, 3), turn_escape=escape)
    sides = [map_clearance(pose, walls, math.radians(a)) for a in (30, -30)]
    hint = None
    if all(math.isfinite(v) for v in sides) and abs(sides[0] - sides[1]) > .1:
        hint = 'left' if sides[0] > sides[1] else 'right'
    if not math.isfinite(ahead):
        # Inside the surveyed room the outline is closed: no wall within MAP_MAX_RANGE_M ahead
        # means open floor that far (old_map room, 4.9 m: facing the far wall stalled the
        # 2026-12-15 m27 run as 'unknown' with stereo 'unknown' too).
        ahead = MAP_MAX_RANGE_M
    state = 'clear' if ahead - margin > check_distance_m else 'blocked'
    # The route corridor widens by the pose error: at the 07:19 m23 run's contact the
    # partition end was 0.13-0.145 m beside the centreline (path corridor 0.125 'free',
    # pose std 0.055) and path_forward drove on.
    path = min(map_clearance(pose, walls, half_width_m=PATH_HALF_WIDTH_M + p.get('std_m', .05)), MAP_MAX_RANGE_M)
    return dict(state=state, clearance_m=round(ahead, 3), turn_hint=hint, margin_m=round(margin, 3),
                path_clearance_m=round(path, 3) if math.isfinite(path) else None, **turn)


# The robot counts as a circle of ROBOT_RADIUS_M about the wheel-axle midpoint (2026-12-11,
# user: treat the nano as 20-25 cm across): body 17 x 12.7 cm, corners ~0.12 m from the axle.
ROBOT_RADIUS_M = .125
LENS_AHEAD_OF_AXLE_M = .03          # lens ahead of the axle (mount design value, not measured)
ROBOT_FRONT_M = ROBOT_RADIUS_M - LENS_AHEAD_OF_AXLE_M   # circle front ahead of the pose point
PATH_HALF_WIDTH_M = ROBOT_RADIUS_M  # corridor for steps along a planned route (was 0.09)
MAP_CORRIDOR_HALF_WIDTH_M = ROBOT_RADIUS_M + .02   # map check ahead (was 0.12, on the lens)
PATH_MARGIN_M = .15        # map room kept in front of the robot when following a planned route

# Body geometry (2026-12-11). The pose is the LEFT LENS, not the robot. The body centreline is
# half the stereo baseline to the lens' right, and the robot turns about the wheel axle
# midpoint LENS_AHEAD_OF_AXLE_M behind the lens (mount design value, not tape-measured).
# With map checks centred on the lens, the right side of the body had ~1 cm of the corridor
# margin, and planned routes and in-place turns put the body onto partition ends
# (2026-12-11 07:01 m22 run at the north partition's east end).
LENS_RIGHT_OF_LEFT_M = .05
BODY_LENGTH_M, BODY_WIDTH_M = .1705, .1265
BODY_FRONT_M = .07 + LENS_AHEAD_OF_AXLE_M                  # axle to front (lens 7 cm behind it)
BODY_REAR_M = BODY_LENGTH_M - BODY_FRONT_M                 # axle to rear
SWEEP_RADIUS_M = max(ROBOT_RADIUS_M, math.hypot(max(BODY_FRONT_M, BODY_REAR_M), BODY_WIDTH_M / 2))
TURN_MARGIN_M = 0.         # the robot circle already has ~5 mm over the body corners
TURN_ESCAPE_M, MAX_TURN_ESCAPES = .06, 2


def axle_pose(pose):
    """(x, y, yaw) of the rotation centre for a left-lens pose."""
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    return (x + LENS_RIGHT_OF_LEFT_M * s_ - LENS_AHEAD_OF_AXLE_M * c,
            y - LENS_RIGHT_OF_LEFT_M * c - LENS_AHEAD_OF_AXLE_M * s_, yaw)


def centreline_pose(pose):
    """The body centreline at the lens' position along the heading (map corridor origin)."""
    x, y, yaw = pose
    return (x + LENS_RIGHT_OF_LEFT_M * math.sin(yaw), y - LENS_RIGHT_OF_LEFT_M * math.cos(yaw), yaw)


def free_wall_ends(walls, gap_m=.05):
    """Wall end points no other wall touches (partition ends), e.g. (0.4765, 0.4515)."""
    def seg_dist(p, a, b):
        ex, ey = b[0] - a[0], b[1] - a[1]
        length2 = ex * ex + ey * ey
        u = 0. if length2 == 0 else max(0., min(1., ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / length2))
        return math.hypot(p[0] - a[0] - u * ex, p[1] - a[1] - u * ey)
    ends = []
    for i, (a, b) in enumerate(walls):
        for e in (a, b):
            if all(seg_dist(e, *w) >= gap_m for j, w in enumerate(walls) if j != i):
                ends.append((float(e[0]), float(e[1])))
    return ends


def turn_room(pose, walls, margin_m=0.):
    """(room_m, escape) for an in-place turn at a left-lens pose: room_m < 0 when the swept
    circle of the body (+ margin) reaches a wall; escape: the straight move ('reverse' or
    'forward', TURN_ESCAPE_M) that gains the most room, or None when neither gains 1 cm.
    A wall end beside the body counts too: the 07:19 m23 run turned left with the north
    partition's east end beside it (room -0.03 m, no escape tried) and hit it."""
    ax, ay, yaw = axle_pose(pose)
    c, s_ = math.cos(yaw), math.sin(yaw)
    best = nearest_wall_m((ax, ay), walls)
    room = best - SWEEP_RADIUS_M - TURN_MARGIN_M - margin_m
    if room >= 0 or not math.isfinite(best):
        return room, None
    gains = {name: nearest_wall_m((ax + k * TURN_ESCAPE_M * c, ay + k * TURN_ESCAPE_M * s_), walls) - best
             for name, k in (('forward', 1), ('reverse', -1))}
    name = max(gains, key=gains.get)
    return room, name if gains[name] >= .01 else None


def path_forward(result, goal, pulse_m):
    """Let a planned forward step through when only the room map says 'blocked'.

    The planner keeps GoalPlanner.RADIUS_M (14 cm) off the walls, but the map check wanted
    the check distance (0.5 m) free along the heading, so a route past a wall corner or along
    a wall could never be driven (2026-12-10 m23 run). With a route to follow, the map only
    has to leave min(distance to the next waypoint, one pulse) plus ROBOT_FRONT_M +
    PATH_MARGIN_M (and the pose margin) free, in a +-PATH_HALF_WIDTH_M corridor: the route runs
    14 cm off a wall, where the usual +-12 cm corridor left 2 cm for heading error.
    path_forward_m caps the pulse. Camera 'blocked' (stereo or wall lines) is never overridden.
    """
    if not (goal and goal[0] == 'forward' and result.get('state') == 'blocked' and result.get('source') == 'map'):
        return result
    room = result.get('map') or {}
    ahead = room.get('path_clearance_m', room.get('clearance_m'))
    if ahead is None:
        return result
    free_m = ahead - room.get('margin_m', 0.) - ROBOT_FRONT_M - PATH_MARGIN_M
    waypoint_m = goal[2] if len(goal) > 2 else goal[1]
    if free_m < min(waypoint_m, pulse_m):
        return dict(result, path_free_m=round(free_m, 3))
    return dict(result, state='clear', source='map_path', path_forward_m=round(min(free_m, waypoint_m), 3))


def combine(stereo, wall, room=None):
    """Corridor state from the wall floor lines, stereo and the room map, camera first.

    0. The map (trusted pose) says blocked: blocked. The camera may only add blocks, never
       clear a map block (a wall end or corner beside the image edge shows no floor line).
    1. A wall floor line inside the check distance: blocked. A floor line spanning the
       corridor beyond it: clear (on the glossy floor stereo reports false obstacles at
       0.38-0.46 m, and anything really in between would hide part of the line).
    2. Otherwise a stereo obstacle: blocked.
    3. Otherwise the room map (trusted nano pose + surveyed 3d-marker walls) may say
       blocked, and turns a camera 'unknown' into 'clear' when its corridor is free.
    4. Otherwise stereo decides ('clear' only on free floor seen).
    The map's turn hint (side with more room) is used when the camera gives none.
    """
    room = room or dict(state='unknown', clearance_m=None)
    if room['state'] == 'blocked' and 'blocked' not in (wall['state'], stereo['state']):
        # 2026-12-10 17:28: the floor line of the partition 0.7-0.9 m ahead said 'clear'
        # while the map had the partition's east end 0.28 -> 0.02 m ahead; the robot drove
        # into it. A wall end or corner near the image edge leaves no floor line to see,
        # so a map wall clearly nearer than the seen line blocks.
        result = dict(stereo, state='blocked', clearance_m=room['clearance_m'], source='map')
    elif wall['state'] in ('clear', 'blocked'):
        result = dict(stereo, state=wall['state'], clearance_m=wall['clearance_m'], source='wall')
    elif stereo['state'] == 'blocked':
        result = dict(stereo, source='stereo')
    elif room['state'] == 'blocked':
        result = dict(stereo, state='blocked', clearance_m=room['clearance_m'], source='map')
    elif stereo['state'] == 'clear':
        result = dict(stereo, source='stereo')
    elif room['state'] == 'clear':
        result = dict(stereo, state='clear', clearance_m=room['clearance_m'], source='map')
    else:
        result = dict(stereo, source='stereo')
    if not result.get('turn_hint') and room.get('turn_hint'):
        result['turn_hint'] = room['turn_hint']
    result['map'] = room
    result['wall'] = wall
    result['stereo_state'] = stereo['state']
    return result


# ---- go to a marker ------------------------------------------------------------------------
class GoalPlanner:
    """Route on the room walls to a viewpoint in front of a marker, and what to do next.

    Grid: GRID_M cells, walls inflated by RADIUS_M (robot half width plus margin). The goal
    is VIEW_M along the marker normal. Places where the camera kept saying 'blocked' are
    added as obstacles (block_ahead), so a gap that is narrower than the map says is given
    up and another route, or the nearest reachable viewpoint, is tried.
    """
    CAMERA_MARK_GAP_M = .10      # body to a camera mark (walls: RADIUS_M - ROBOT_RADIUS_M = 6 cm); raise in steps
    GRID_M, RADIUS_M, VIEW_M = .02, ROBOT_RADIUS_M + .06, .8   # robot circle + 6 cm (route corridor + pose error), around the axle
    LOOKAHEAD_M, ALIGN_DEG, REACHED_M = .5, 10., .2   # ALIGN 20 -> 10 deg: 20 deg off over a 0.5 m step is 17 cm sideways (2026-12-11 07:33 m22 run: 8 reverses)
    FACE_DEG = 8.                 # arrival heading tolerance (a 0.1 s turn pulse is ~8 deg)
    TURN_DEG_PER_S = 85.          # 0.35 s turn pulses are ~30 deg at angular 0.5
    MAX_TURN_S = .8               # one goal turn up to ~70 deg (was 0.35 s: six checks for a
                                  # half turn, 2026-12-11 07:26); the swept circle is checked first

    def __init__(self, walls, marker=None, bounds=None, point=None, heading_deg=None, face_xy=None):
        import cv2 as _cv2
        self.cv2 = _cv2
        if bounds is None:        # the walls' box + 0.3 m (map2 room: about (-3.1, 1.5, -0.6, 2.4))
            xs = [p[0] for w in walls for p in w]
            ys = [p[1] for w in walls for p in w]
            bounds = (min(xs) - .3, max(xs) + .3, min(ys) - .3, max(ys) + .3)
        self.x0, self.x1, self.y0, self.y1 = bounds
        self.nx = int((self.x1 - self.x0) / self.GRID_M)
        self.ny = int((self.y1 - self.y0) / self.GRID_M)
        self.walls = np.zeros((self.ny, self.nx), np.uint8)
        for a, b in walls:
            _cv2.line(self.walls, self.cell(*a)[::-1], self.cell(*b)[::-1], 255, 1)
        # Free wall ends (partition ends): rounding them needs the pose most, and the 08:00
        # m23 run hit the north partition's east end again 0.185 m off the route on an IMU
        # pose (std 0.055-0.09): keep END_CLEAR_M off them where the room allows.
        self.ends = np.zeros_like(self.walls)
        r = int(round(self.END_CLEAR_M / self.GRID_M))
        for e in free_wall_ends(walls):
            _cv2.circle(self.ends, self.cell(*e)[::-1], r, 255, -1)
        self.extra = np.zeros_like(self.walls)
        self.extra_t = np.zeros(self.walls.shape, np.float64)   # monotonic time each mark was set
        self.extra_first = np.zeros(self.walls.shape, np.float64)  # ... first set
        self.held = np.zeros(self.walls.shape, bool)            # seen again later: it stands
        self.free_n = np.zeros(self.walls.shape, np.int16)      # views in a row that saw floor there
        self.sticky = np.zeros(self.walls.shape, bool)          # bump marks: the camera missed those
        self.peer = np.zeros_like(self.walls)     # another robot and its lidar (set_peer)
        self.peer_key = None
        self.peer_centre_m = None                 # axle distance to the nearest robot centre (set_peer)
        self._inflate()
        self.set_goal(marker, point, heading_deg, face_xy)

    def set_goal(self, marker=None, point=None, heading_deg=None, face_xy=None):
        """A viewpoint VIEW_M in front of a marker (facing it), or a plain (x, y) point, then
        facing heading_deg when given (the web's arrival direction), or facing face_xy (the
        marker the point is for) from wherever within REACHED_M it stopped."""
        self.heading = None if heading_deg is None else math.radians(heading_deg)
        self.face = None if face_xy is None else (float(face_xy[0]), float(face_xy[1]))
        if marker is not None:
            yaw = math.radians(marker['normal_yaw_deg'])
            self.marker = (marker['x_m'], marker['y_m'])
            self.goal = (marker['x_m'] + self.VIEW_M * math.cos(yaw), marker['y_m'] + self.VIEW_M * math.sin(yaw))
        else:
            self.marker, self.goal = None, (float(point[0]), float(point[1]))
        self.last_route = None    # a route kept for reuse led to the old goal

    def cell(self, x, y):
        return (min(self.ny - 1, max(0, int((y - self.y0) / self.GRID_M))),
                min(self.nx - 1, max(0, int((x - self.x0) / self.GRID_M))))

    def point(self, c):
        return (self.x0 + (c[1] + .5) * self.GRID_M, self.y0 + (c[0] + .5) * self.GRID_M)

    CORE_M = .10                  # never plan through this close to an obstacle (robot circle 0.125)
    WALL_COST = 2.                # A*: extra cost factor per step right at RADIUS_M, 0 past WIDE_M
    WIDE_M = .24                  # preferred distance off walls where the room allows
    MARK_WIDE_M = .45             # preferred axle distance off a camera mark (box) where the room allows:
                                  # 2026-12-23 15:39 passed 0.28 m off a box's marks with room to spare
    MARK_COST = 4.                # A*: extra cost factor per step at the hard mark gap, 0 past MARK_WIDE_M
    PEER_WIDE_M = .70             # preferred axle distance from another robot's centre where the room allows:
                                  # 2026-12-23 17:26 the route ran 0.5 m from the parked TurtleBot and a
                                  # 13 cm pose error put the nano 0.39 m from it (bodies ~5 cm apart)
    PEER_COST = 4.
    END_CLEAR_M = .30             # axle off a free wall end (robot circle + 17.5 cm) where the room allows

    def _inflate(self):
        def grow(m, src=None):
            r = int(round(m / self.GRID_M))
            kernel = self.cv2.getStructuringElement(self.cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
            if src is None:
                src = np.maximum(np.maximum(self.walls, self.extra), self.peer)
            return self.cv2.dilate(src, kernel) > 0
        self.blocked, self.core, self.wide = grow(self.RADIUS_M), grow(self.CORE_M), grow(self.WIDE_M)
        # The core without the other robot: its disk is already padded (PEER_ROUTE_PAD_M), and
        # a nano that drifted into that pad could not leave it (2026-12-23 17:26: 0.39 m from
        # the parked TurtleBot's centre, inside its core, every plan failed: goal_unreachable).
        self.core_fixed = (grow(self.CORE_M, np.maximum(self.walls, self.extra))
                           if self.peer.any() else self.core)
        if self.CAMERA_MARK_GAP_M > self.RADIUS_M - ROBOT_RADIUS_M and self.extra.any():
            # Camera marks get more room than the map's walls: a plain box is marked at its
            # edges only and up to ~0.1 m off (2026-12-18 11:26: passed 5 cm off the marks, hit).
            self.blocked |= grow(ROBOT_RADIUS_M + self.CAMERA_MARK_GAP_M, self.extra)
        self.blocked_ends = self.blocked | (self.ends > 0)
        self.route_mask = self.blocked_ends
        obstacles = np.maximum(np.maximum(self.walls, self.extra), self.peer)
        self.wall_dist_m = self.cv2.distanceTransform((obstacles == 0).astype(np.uint8),
                                                      self.cv2.DIST_L2, 5) * self.GRID_M
        self.mark_dist_m = (self.cv2.distanceTransform((self.extra == 0).astype(np.uint8), self.cv2.DIST_L2, 5)
                            * self.GRID_M if self.extra.any() else None)

    def block_ahead(self, pose, distance_m=.3, width_m=.2, right_m=0.):
        """Mark the floor just ahead of pose as an obstacle (the camera kept seeing one);
        right_m shifts the patch to the right of the heading (- left)."""
        x, y, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        now = monotonic()
        for along in np.arange(distance_m - .05, distance_m + .051, self.GRID_M):
            for side in np.arange(-width_m / 2, width_m / 2 + 1e-9, self.GRID_M) - right_m:
                cell = self.cell(x + along * c - side * s_, y + along * s_ + side * c)
                self.extra[cell], self.extra_t[cell] = 255, now
                self.sticky[cell] = self.held[cell] = True
        self._inflate()

    def mark_seen(self, pose, points):
        """Mark obstacle points seen by the camera: pose is the body centreline at the lens
        (centreline_pose), points (right +, forward) in metres. Returns the cells newly marked."""
        x, y, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        self.last_marks = []
        now = monotonic()
        k = int(math.ceil(MARK_HELD_NEAR_M / self.GRID_M))
        for lat, fwd in points:
            cell = self.cell(x + fwd * c + lat * s_, y + fwd * s_ - lat * c)
            self.extra_t[cell] = now
            self.free_n[cell] = 0
            r0, c0 = max(cell[0] - k, 0), max(cell[1] - k, 0)
            win = (slice(r0, cell[0] + k + 1), slice(c0, cell[1] + k + 1))
            old = (self.extra[win] > 0) & (now - self.extra_first[win] >= MARK_HELD_AFTER_S)
            if not self.extra[cell]:
                self.extra[cell] = 255
                self.extra_first[cell] = now
                self.held[cell] = False
                self.last_marks.append(cell)
            if old.any():                  # seen there before, a while ago: it stands
                self.held[win] |= self.extra[win] > 0
        if self.last_marks:
            self._inflate()
        return len(self.last_marks)

    def clear_seen(self, pose, line, reach_m=DEPTH_MARK_REACH_M):
        """Re-check of the marks in view: pose as for mark_seen, line the floor line
        [(u, v, right_m, forward_m)] of the same view. A mark well short of the floor end seen
        through it is open floor; after SEEN_FREE_TIMES such views it goes (bump marks stay).
        Returns the cells cleared."""
        rows, cols = np.nonzero((self.extra > 0) & ~self.sticky)
        pts = [(q[2], q[3]) for q in line or () if len(q) >= 4]
        if not len(rows) or not pts:
            return 0
        x, y, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        bearing = np.array([math.atan2(lat, fwd) for lat, fwd in pts])
        rng = np.array([math.hypot(lat, fwd) for lat, fwd in pts])
        cx = self.x0 + (cols + .5) * self.GRID_M - x
        cy = self.y0 + (rows + .5) * self.GRID_M - y
        fwd, lat = cx * c + cy * s_, cx * s_ - cy * c
        r = np.hypot(lat, fwd)
        view = (fwd >= FLOOR_LINE_NEAR_M) & (r <= reach_m)
        cleared = 0
        for i in np.nonzero(view)[0]:
            off = np.abs(bearing - math.atan2(lat[i], fwd[i]))
            j = int(np.argmin(off))
            cell = (rows[i], cols[i])
            if off[j] > math.radians(SEEN_FREE_BEARING_DEG):
                continue
            if r[i] < rng[j] - SEEN_FREE_MARGIN_M:
                self.free_n[cell] += 1
                if self.free_n[cell] >= SEEN_FREE_TIMES:
                    self.extra[cell], self.free_n[cell] = 0, 0
                    cleared += 1
            else:
                self.free_n[cell] = 0
        if cleared:
            self._inflate()
        return cleared

    def clear_near(self, xys, radius_m):
        """Forget camera marks (not bump marks) within radius_m of the points (map x, y): where
        a moving object was marked before it was known to move. Returns the cells cleared."""
        if not self.extra.any() or not xys:
            return 0
        rows, cols = np.ogrid[:self.ny, :self.nx]
        xs, ys = self.x0 + (cols + .5) * self.GRID_M, self.y0 + (rows + .5) * self.GRID_M
        near = np.zeros(self.extra.shape, bool)
        for x, y in xys:
            near |= (xs - x) ** 2 + (ys - y) ** 2 <= radius_m ** 2
        gone = near & (self.extra > 0) & ~self.sticky
        n = int(gone.sum())
        if n:
            self.extra[gone] = 0
            self._inflate()
        return n

    def drop_last_marks(self):
        """Undo the cells the last mark_seen added (they shut the goal off); older marks stay
        (clearing them all let the route swing back through the box every few checks,
        2026-12-16 home run: left, right, left for 2 minutes)."""
        cells = getattr(self, 'last_marks', [])
        for cell in cells:
            self.extra[cell] = 0
        self.last_marks = []
        if cells:
            self._inflate()
        return len(cells)

    def set_peer(self, robots=(), points=(), keep_clear=None):
        """The other robots (dict x, y, radius_m: their footprint disk) and their lidar points
        (map x, y) as obstacles; replaces the last set. keep_clear (x, y): no point within
        PEER_KEEP_CLEAR_M of it (our own body, seen by their lidar). Returns True if changed."""
        grid = np.zeros_like(self.walls)
        for r in robots:
            centre = self.cell(r['x'], r['y'])[::-1]
            self.cv2.circle(grid, centre, int(round((r.get('radius_m', .22) + PEER_ROUTE_PAD_M) / self.GRID_M)), 255, -1)
        for x, y in points:
            if keep_clear is not None and math.hypot(x - keep_clear[0], y - keep_clear[1]) < self.PEER_KEEP_CLEAR_M:
                continue
            grid[self.cell(x, y)] = 255
        key = grid.tobytes()
        if key == self.peer_key:
            return False
        self.peer, self.peer_key = grid, key
        if robots:
            centres = np.full_like(self.walls, 255)
            for r in robots:
                centres[self.cell(r['x'], r['y'])] = 0
            self.peer_centre_m = self.cv2.distanceTransform(centres, self.cv2.DIST_L2, 5) * self.GRID_M
        else:
            self.peer_centre_m = None
        self._inflate()
        return True

    PEER_KEEP_CLEAR_M = .25

    def marks_xy(self, step=1):
        """Centres of the marked cells (map x, y)."""
        rows, cols = np.nonzero(self.extra)
        return [(round(self.x0 + (c + .5) * self.GRID_M, 3), round(self.y0 + (r + .5) * self.GRID_M, 3))
                for r, c in list(zip(rows, cols))[::step]]

    def expire_marks(self, keep_s=MARK_KEEP_S, now=None):
        """Forget marks older than keep_s. True if any went."""
        now = monotonic() if now is None else now
        old = (self.extra > 0) & ((now - self.extra_t > keep_s)
                                  | (~self.held & ~self.sticky & (now - self.extra_first > MARK_ONCE_KEEP_S)))
        if old.any():
            self.extra[old] = 0
            self.sticky[old] = False
            self._inflate()
            return True
        return False

    def clear_marks(self):
        """Forget every camera mark (new goal, or the marks shut the goal off)."""
        if self.extra.any():
            self.extra[:] = 0
            self.sticky[:] = False
            self._inflate()
            return True
        return False

    def plan(self, start):
        """Cells from start to the goal (or to the reachable cell nearest it), and the miss (m).

        Planned WIDE_M off the walls where the room allows, else RADIUS_M: a route 14 cm off a
        wall corner could not pass the map check ahead (+-9 cm corridor, 22 cm in front, pose
        margin) once the heading was a few degrees off, as when rounding the partition's
        north end toward marker 23.
        """
        s0 = self.cell(*start)
        # The robot stands where a camera block was marked: whatever was seen (a person,
        # 2026-12-10 m23 run) is not there any more.
        rows, cols = np.ogrid[:self.ny, :self.nx]
        here = (rows - s0[0]) ** 2 + (cols - s0[1]) ** 2 <= ((self.CORE_M + self.GRID_M) / self.GRID_M) ** 2
        if self.extra[here].any():
            self.extra[here] = 0
            self._inflate()
        cached = self._reuse(start)
        if cached is not None:
            return cached
        wide = self._search(s0, self.blocked_ends, self.RADIUS_M)
        if wide[1] <= 2 * self.GRID_M:
            self.route_mask = self.blocked_ends
            self.last_route = (wide, self.blocked_ends)
            return wide
        self.route_mask = self.blocked
        route = self._search(s0, self.blocked, self.RADIUS_M)
        self.last_route = (route, self.blocked)
        return route

    REUSE_OFF_M = .06        # still this near the last route: follow its rest, no new search

    def _reuse(self, start):
        """The rest of the last route when start is still on it (A* took ~1 s a check on the
        Nano in the 2026-12-15 old_map room, 'rest' in the decision timings)."""
        last = getattr(self, 'last_route', None)
        if last is None or last[1] is not self.route_mask:
            return None
        (points, miss), _ = last
        if len(points) < 2:
            return None
        d = [math.hypot(p[0] - start[0], p[1] - start[1]) for p in points]
        i = int(np.argmin(d))
        if d[i] > self.REUSE_OFF_M:
            return None
        rest = [tuple(start)] + [tuple(p) for p in points[i + 1:]]
        if len(rest) < 2:
            rest = [tuple(start), tuple(points[-1])]
        self.last_route = ((rest, miss), last[1])
        return rest, miss

    def _search(self, s0, blocked, radius_m):
        from collections import deque
        g = self.cell(*self.goal)
        free = ~blocked
        # The robot may stand inside the inflation (a camera block marked just ahead, a wall
        # it drifted near): let it leave through inflated cells near it, never through the
        # core. Only the start cell was free before, and in the 2026-12-10 m23 run a block
        # marked around the robot left no route: it turned to marker 23 and waited.
        rows, cols = np.ogrid[:self.ny, :self.nx]
        reach = (radius_m + 2 * self.GRID_M) / self.GRID_M
        free |= ((rows - s0[0]) ** 2 + (cols - s0[1]) ** 2 <= reach ** 2) & ~self.core_fixed
        free[s0] = True
        # A* (2026-12-11, replaced breadth-first search): step cost = length (diagonal sqrt 2)
        # x (1 + WALL_COST inside WIDE_M of a wall, growing toward RADIUS_M), so the route is
        # short and smooth and keeps away from walls where the room allows; RADIUS_M stays hard.
        import heapq
        near = np.clip((self.WIDE_M - self.wall_dist_m) / (self.WIDE_M - self.RADIUS_M), 0., 1.)
        weight = 1. + self.WALL_COST * near
        if getattr(self, 'mark_dist_m', None) is not None:
            # Boxes the camera marked: keep well off them where the room allows (soft; the hard
            # limit stays ROBOT_RADIUS_M + CAMERA_MARK_GAP_M, so no way is closed by this).
            hard = ROBOT_RADIUS_M + self.CAMERA_MARK_GAP_M
            weight = weight + self.MARK_COST * np.clip((self.MARK_WIDE_M - self.mark_dist_m)
                                                       / (self.MARK_WIDE_M - hard), 0., 1.)
        if getattr(self, 'peer_centre_m', None) is not None:
            # Other robots: keep PEER_WIDE_M from their centres where the room allows (soft; the
            # padded disk stays the hard limit, so no way is closed by this).
            hard = .22 + PEER_ROUTE_PAD_M + self.RADIUS_M
            weight = weight + self.PEER_COST * np.clip((self.PEER_WIDE_M - self.peer_centre_m)
                                                       / (self.PEER_WIDE_M - hard), 0., 1.)
        prev = np.full(blocked.shape + (2,), -1, np.int32)
        cost = np.full(blocked.shape, np.inf)
        cost[s0] = 0.
        done = np.zeros_like(blocked)
        heap = [(math.hypot(s0[0] - g[0], s0[1] - g[1]), s0)]
        best, best_d = s0, math.hypot(s0[0] - g[0], s0[1] - g[1])
        while heap:
            _, c = heapq.heappop(heap)
            if done[c]:
                continue
            done[c] = True
            d = math.hypot(c[0] - g[0], c[1] - g[1])
            if d < best_d:
                best, best_d = c, d
            if d == 0:
                break
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                n = (c[0] + dy, c[1] + dx)
                if not (0 <= n[0] < self.ny and 0 <= n[1] < self.nx) or done[n] or not free[n]:
                    continue
                step = (1.4142135623730951 if dy and dx else 1.) * (weight[c] + weight[n]) / 2
                if cost[c] + step < cost[n]:
                    cost[n] = cost[c] + step
                    prev[n] = c
                    heapq.heappush(heap, (cost[n] + math.hypot(n[0] - g[0], n[1] - g[1]), n))
        path = [best]
        while path[-1] != s0:
            path.append(tuple(prev[path[-1]]))
        return [self.point(c) for c in path[::-1]], best_d * self.GRID_M

    def line_clear(self, a, b):
        """A straight drive from a to b stays off the inflated walls (near a, off the core)."""
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.GRID_M / 2)))
        for i in range(1, n + 1):
            x, y = a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n
            grid = self.core if math.hypot(x - a[0], y - a[1]) < self.RADIUS_M else self.route_mask
            if grid[self.cell(x, y)]:
                return False
        return True

    def advise(self, pose):
        """('turn', 'left'|'right', s) | ('forward', max_m) | ('done', None) for the rotation
        centre's pose (x, y, yaw) (axle_pose of the lens pose)."""
        path, miss = self.plan(pose[:2])
        end = path[-1]
        if math.hypot(pose[0] - end[0], pose[1] - end[1]) <= self.REACHED_M:
            if self.marker is None and self.heading is None:
                return ('done', round(miss, 2))
            if self.marker is None:
                # Arrival heading: in-place turns on the IMU heading (the pose yaw between
                # marker fixes) until within FACE_DEG. Toward the point's marker when known:
                # stopped 18 cm beside M27, its fixed 90 deg left the marker 9 deg off
                # (2026-12-23 12:51).
                want = self.heading
                if getattr(self, 'face', None) is not None:
                    want = math.atan2(self.face[1] - pose[1], self.face[0] - pose[0])
                err = math.degrees(math.atan2(math.sin(want - pose[2]), math.cos(want - pose[2])))
                if abs(err) <= self.FACE_DEG:
                    return ('done', round(miss, 2))
                return ('turn', 'left' if err > 0 else 'right',
                        min(self.MAX_TURN_S, max(.1, abs(err) / self.TURN_DEG_PER_S)))
            bearing = math.atan2(self.marker[1] - pose[1], self.marker[0] - pose[0])
            err = math.degrees(math.atan2(math.sin(bearing - pose[2]), math.cos(bearing - pose[2])))
            if abs(err) <= self.ALIGN_DEG:
                return ('done', round(miss, 2))
            return ('turn', 'left' if err > 0 else 'right', min(self.MAX_TURN_S, max(.1, abs(err) / self.TURN_DEG_PER_S)))
        # Steer to the farthest route point within LOOKAHEAD_M that a straight drive reaches
        # without entering the inflated walls: aiming at a point past a partition end cut the
        # corner (2026-12-11 07:01 m22 run).
        target = None
        for p in path[1:]:
            if math.hypot(p[0] - pose[0], p[1] - pose[1]) > self.LOOKAHEAD_M:
                break
            if self.line_clear(pose[:2], p):
                target = p
        if target is None:
            target = path[min(len(path) - 1, 3)]
        bearing = math.atan2(target[1] - pose[1], target[0] - pose[0])
        err = math.degrees(math.atan2(math.sin(bearing - pose[2]), math.cos(bearing - pose[2])))
        if abs(err) > self.ALIGN_DEG:
            return ('turn', 'left' if err > 0 else 'right', min(self.MAX_TURN_S, max(.1, abs(err) / self.TURN_DEG_PER_S)))
        remaining = len(path) * self.GRID_M
        return ('forward', remaining, round(math.hypot(target[0] - pose[0], target[1] - pose[1]), 3))


def parse_goals(text, markers):
    """'m23,m25,0.5:0.2,1:1:90' -> [('marker', 23), ('marker', 25), ('point', (0.5, 0.2)),
    ('point', (1., 1., 90.))]: a third number is the heading (deg) to face on arrival."""
    goals = []
    for item in text.split(','):
        item = item.strip()
        if item.lower().startswith('m'):
            if item[1:] not in markers:
                raise ValueError('unknown marker %s' % item)
            goals.append(('marker', int(item[1:])))
        else:
            parts = [float(v) for v in item.split(':')]
            if len(parts) not in (2, 3):
                raise ValueError('point goal is x:y or x:y:heading_deg, not %s' % item)
            goals.append(('point', tuple(parts)))
    if not goals:
        raise ValueError('no patrol goals')
    return goals


class Rectifier:
    """Raw camera frames -> rectified grey frames, from the CameraInfo K, D, R, P of each side."""

    def __init__(self, cv2, infos, size):
        self.cv2, self.maps = cv2, {}
        for side, info in infos.items():
            k = np.asarray(info['k'], float).reshape(3, 3)
            p = np.asarray(info['p'], float).reshape(3, 4)
            r = np.asarray(info['r'], float).reshape(3, 3)
            self.maps[side] = cv2.initUndistortRectifyMap(k, np.asarray(info['d'], float), r, p[:, :3],
                                                          size, cv2.CV_16SC2)

    def __call__(self, side, gray):
        a, b = self.maps[side]
        return self.cv2.remap(gray, a, b, self.cv2.INTER_LINEAR)


# ---- the image half of a check, on the laptop (scripts/laptop_check.py) --------------------
# Stereo + wall model + floor end take ~1.5 s a pair on the Nano (2026-12-15 16:46 go run:
# stereo ~700 ms, wall ~800 ms), so the robot saw the corridor only every 1.5-2 s. They need
# no pose or map, so the laptop runs them on the same JPEG pairs and sends the result on
# LAPTOP_TOPIC; the Nano matches it to the frames it holds and does the pose/map half.
LAPTOP_TOPIC = '/laptop/check'
LAPTOP_ALIVE_S = .8         # no laptop result for this long: the Nano checks its own images again
LAPTOP_MAX_AGE_S = .8       # a laptop result for frames that arrived on the Nano longer ago is not used
FRAME_KEEP = 30             # recent frames kept per side to match laptop results (~2 s at 15 fps)
OFFLOAD_PARAMS = ('check_distance', 'camera_height', 'camera_pitch', 'partition_height', 'wall_scale',
                  'no_floor_end', 'stereo_highpass', 'near_guard')


def drop_floor_marks(color, line):
    """Floor-line points the hand-labelled model (scripts/floor_model.py edges) calls a floor
    reflection or floor tape are left out. Unchanged without the model file or OpenCV ml."""
    if not line:
        return line
    if drop_floor_marks.model is None:
        drop_floor_marks.model = False
        try:
            import cv2
            import floor_model
            path = floor_model.EDGE_MODEL
            if not path.exists():                      # on the Nano: beside this script
                path = Path(__file__).resolve().parent / path.name
            if path.exists():
                drop_floor_marks.model = (cv2.ml.RTrees_load(str(path)), floor_model)
        except (ImportError, AttributeError):
            pass
    if not drop_floor_marks.model:
        return line
    model, fm = drop_floor_marks.model
    share = fm.edge_fake_share(model, color, [(q[0], q[1]) for q in line])
    return [q for q, s in zip(line, share) if s < fm.EDGE_FAKE_SHARE]


drop_floor_marks.model = None


MARKER_BOARD_MARGIN = .6    # ArUco quad grown by this (its white board): stereo there is not marked;
                            # the pattern matched ~0.45 m short (2026-12-22 10:50:29, marker 30)
SPECK_MIN_CELLS = 3         # depth cells in a group (DEPTH_MARK_GRID_M apart) below this are specks:
SPECK_LINK_M = .06          # floor dirt, tape ends (2026-12-22 10:46:52, 10:47:39) ...
SPECK_KEEP_NEAR_M = .4      # ... but any cell this near (forward) is kept


def drop_specks(cells, min_cells=SPECK_MIN_CELLS, link_m=SPECK_LINK_M, near_m=SPECK_KEEP_NEAR_M):
    """Depth cells (right +, forward) without small far groups."""
    cells = list(cells)
    keep = []
    for g in cluster_points(cells, link_m):
        if len(g) >= min_cells:
            keep += [cells[i] for i in g]
        else:
            keep += [cells[i] for i in g if cells[i][1] < near_m]
    return sorted(keep)


def marker_board_mask(cv2, color, shape, margin=MARKER_BOARD_MARGIN):
    """Boolean mask (of `shape`, the disparity image) over the ArUco boards in view, or None."""
    quads = bw.marker_quads(color, margin=margin)     # no fill needed here, only where the boards are
    if not quads:
        return None
    k = shape[1] / color.shape[1]
    mask = np.zeros(shape, np.uint8)
    for q in quads:
        cv2.fillConvexPoly(mask, np.round(np.asarray(q) * k).astype(np.int32), 1)
    return mask > 0


def image_checks(cv2, checker, geometry, info, color, gray_right, args):
    """Stereo corridor, wall floor lines and floor end of one rectified pair.

    Returns (image, disparity); image = dict(stereo, wall_pts, floor_end, wall_error, ms).
    """
    from time import monotonic as clock
    t0 = clock()
    blobs = []
    disparity = checker.filtered_disparity(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), gray_right, info=blobs)
    xyz, rows, cols = so.points_from_disparity(disparity, geometry)
    boards = marker_board_mask(cv2, color, disparity.shape)
    if boards is not None and len(xyz):
        on = boards[rows, cols] & (xyz[:, 2] >= SPECK_KEEP_NEAR_M)   # a thing right in front stays
        xyz, rows, cols = xyz[~on], rows[~on], cols[~on]
    offset = geometry['baseline'] / 2
    edges = floor_line(color, info['p'], args.camera_height, args.camera_pitch, offset)
    line = drop_floor_marks(color, edges)
    if edges and len(xyz):
        # Standing points under the floor line are the floor's reflections and mismatches. Floor
        # tape and reflection edges (dropped from the line) are on the floor too: what stereo
        # puts under them is reflection as well (2026-12-17 M28->M29: with them left out, depth
        # marked the glossy floor in front of the tape).
        height, _ = so.floor_heights(so.level_points(xyz, args.camera_pitch), args.camera_height)
        drop = below_floor_line(rows, cols, edges) & (height >= so.OBSTACLE_MIN_HEIGHT_M)
        xyz = xyz[~drop]
    stereo = assess(xyz, args.camera_height, offset, args.check_distance, args.camera_pitch)
    so.guard_clear(stereo, color, gray_right, geometry, args.camera_height, args.camera_pitch)  # off unless NEAR_GUARD
    stereo['floor_line'] = line
    extra = floor_line_cells(line)
    if extra:
        stereo['depth_xz'] = sorted(set(stereo.get('depth_xz') or []) | set(extra))
    if stereo.get('depth_xz'):
        stereo['depth_xz'] = drop_specks(stereo['depth_xz'])
    stereo['floating_blobs'] = sum(1 for b in blobs if not b['grounded'] and b['pixels'] >= 5)
    t_stereo = clock()
    # Wall model image scale: half size is ~4x faster but missed a wall at 1.2 m that full
    # size found (2026-12-09 14:39), so full size is the default.
    sc = args.wall_scale
    small = color if sc == 1 else cv2.resize(color, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
    p_small = np.asarray(info['p'], float).reshape(3, 4).copy()
    p_small[:2] *= sc
    wall_error = None
    try:
        walls = bw.model_partitions(small, p_small.ravel(), info['r'], args.camera_height, args.camera_pitch,
                                    partition_height_m=args.partition_height, min_panel_luma=75.,
                                    mask_markers=True, floor_only=False)['walls']
    except Exception as error:     # the experimental wall model raises on odd views
        walls, wall_error = [], str(error)
    t_wall = clock()
    wall_pts = floor_points(walls, p_small.ravel(), info['r'], args.camera_height, args.camera_pitch)
    fe = None
    if stereo['state'] != 'clear' and not args.no_floor_end:
        fe = floor_end(color, info['p'], args.camera_height, args.camera_pitch, offset)
    return dict(stereo=stereo, wall_pts=wall_pts, floor_end=fe, wall_error=wall_error,
                ms=dict(stereo=round((t_stereo - t0) * 1000), wall=round((t_wall - t_stereo) * 1000))), disparity


def _plain(value):
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return _plain(value.tolist())
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, float):
        return round(value, 4)
    return value


def offload_message(image, left_stamp, right_stamp, args, extra=None):
    """JSON for LAPTOP_TOPIC: the image half of a check for the pair with these header stamps."""
    return json.dumps(dict(_plain(image), left_stamp=left_stamp, right_stamp=right_stamp,
                           params={k: getattr(args, k) for k in OFFLOAD_PARAMS}, **(extra or {})))


def offload_result(text, args):
    """LAPTOP_TOPIC JSON -> image dict as image_checks() gives it; ValueError if unusable."""
    d = json.loads(text)
    mine = {k: getattr(args, k) for k in OFFLOAD_PARAMS}
    theirs = d.get('params') or {}
    differ = sorted(k for k in OFFLOAD_PARAMS
                    if k not in theirs or (theirs[k] != mine[k] and not (
                        isinstance(mine[k], float) and abs(float(theirs[k]) - mine[k]) < 1e-6)))
    if differ:
        raise ValueError('laptop check parameters differ: %s' % ', '.join(differ))
    pairs = lambda v: [tuple(x) for x in (v or [])]   # noqa: E731  (set() needs tuples)
    stereo = dict(d['stereo'], obstacle_xz=pairs(d['stereo'].get('obstacle_xz')),
                  depth_xz=pairs(d['stereo'].get('depth_xz')))
    fe = d.get('floor_end')
    if fe:
        fe = dict(fe, marks=pairs(fe.get('marks')))
    return dict(stereo=stereo, wall_pts=np.asarray(d.get('wall_pts') or [], float).reshape(-1, 2), floor_end=fe,
                wall_error=d.get('wall_error'), ms=d.get('ms') or {},
                left_stamp=float(d['left_stamp']), right_stamp=float(d['right_stamp']))


def pick_offload(results, frames, now, last, max_age_s=LAPTOP_MAX_AGE_S):
    """Newest laptop result whose pair the Nano still holds, arrived within max_age_s and is
    newer than `last` (stamp of the last pair checked).

    results: decoded offload_result() dicts; frames: side -> [(stamp, arrival, message)].
    Returns (result, (left stamp, arrival, message), (right ...)) or None.
    """
    def find(side, stamp):
        for entry in reversed(frames.get(side, ())):
            if abs(entry[0] - stamp) < 1e-6:
                return entry
        return None

    for r in reversed(results):
        if last is not None and r['left_stamp'] <= last + 1e-9:
            break
        left, right = find('left', r['left_stamp']), find('right', r['right_stamp'])
        if left is None or right is None:
            continue
        if now - min(left[1], right[1]) > max_age_s:
            break          # older ones are older still
        return r, left, right
    return None


def skipped_offload(results, frames, last, upto):
    """Laptop results newer than `last` and older than `upto` (left stamps) whose pair the Nano
    still holds: [(arrival of the later frame, result)], oldest first. A replan takes 0.3-0.65 s
    on a quarter of the checks and only the newest result is checked; these still feed the
    moving-object tracker (2026-12-21: a walker was in 1-2 checked views)."""
    def arrival(side, stamp):
        for entry in reversed(frames.get(side, ())):
            if abs(entry[0] - stamp) < 1e-6:
                return entry[1]
        return None
    out = []
    for r in results:
        if (last is not None and r['left_stamp'] <= last + 1e-9) or r['left_stamp'] >= upto - 1e-9:
            continue
        al, ar = arrival('left', r['left_stamp']), arrival('right', r['right_stamp'])
        if al is not None and ar is not None:
            out.append((min(al, ar), r))
    return sorted(out, key=lambda e: e[0])


# ---- behaviour ---------------------------------------------------------------------------
STOP_MARGIN_M = .4          # a forward pulse never ends nearer than this to the seen clearance


# Longest forward pulse. 1 s gave ~0.12 m steps and each step costs a ~2-4 s stop-and-look
# cycle (2026-12-15 m28 run: 4 min for 3.3 m in the big old_map room); the clearance, the
# stop margin and the route room still cap every step.
MAX_FORWARD_PULSE_S = 2.


def forward_pulse_s(clearance_m, base_s=.25, max_s=1., speed_mps=.15, check_distance_m=.5):
    """Longer forward pulses when it is clearly open ahead.

    base_s just past the check distance, growing with the room beyond it up to max_s, and
    never longer than it takes (at speed_mps, an upper estimate: the 2026-12-09 run covered
    ~0.37 m in 2.5 s of pulses) to come within STOP_MARGIN_M of the clearance.
    Unknown clearance (stereo free floor without a far surface): base_s.
    """
    if clearance_m is None or not math.isfinite(clearance_m):
        return base_s
    wanted = max(base_s, (clearance_m - check_distance_m) / speed_mps)
    limit = (clearance_m - STOP_MARGIN_M) / speed_mps
    return max(0., min(max_s, wanted, limit))


# 3-cell pack: stop on a 2 s average below min_battery_v (10.7 V, 3.57 V a cell), at once
# below 10.5 V. The single reading sags 0.1-0.2 V under motor load.
BATTERY_AVERAGE_S, BATTERY_HARD_STOP_V = 2., 10.5
# --continuous: the check runs in a thread on the newest pair while a forward pulse goes on;
# a fresh 'clear' view taken during the pulse extends it, at most CONTINUOUS_EXTEND_S ahead,
# so the robot stops within that time when views stop coming. Turns stay stop-and-look
# (2026-12-10 06:26: a pair blurred by a turn gave a false stereo block).
CONTINUOUS_EXTEND_S = .8
CONTINUOUS_MAX_AGE_S = .8   # a view older than this extends nothing; raised to the check time
CONTINUOUS_MAX_AGE_CAP_S = 2.   # (a check took ~1.1 s on 2026-12-10 16:07), never past this
CONTINUOUS_STOP_M = .3      # keep this much of the seen clearance in front at the extension's end
REVERSE_BELOW_M = .35       # blocked nearer than this right after a forward pulse: back up
REVERSE_M, MAX_REVERSES = .08, 2

# ---- contact (IMU) -----------------------------------------------------------------------
# The localizer moves the pose by commanded time, so a robot pinned on a wall kept "driving":
# the 2026-12-11 08:00 m23 run snagged the north partition's east end and the pose ran 0.24 m
# ahead before marker 22 corrected it. The IMU sees a contact three ways:
CONTACT_GRACE_S = .2            # motor spin-up at a pulse start: ignored
CONTACT_REVERSE_GRACE_S = .35   # a turn the other way than the last turn: the gear slack is taken up
                                # first. 2026-12-31 11:43:59: right 0.31 s (no yaw at all), then left
                                # 0.35 s ramping to 39 deg/s read as 'turn_stall' with nothing near
                                # (photo: box 0.97 m ahead); same after a reversal 12-22 16:15:57.
                                # A pinned robot still fires on the next pulse, or within a longer one.
CONTACT_TURN_MIN_FRACTION = .3  # a turn yawing slower than this share of TURN_DEG_PER_S: pinned
CONTACT_FORWARD_YAW_DPS = 25.   # driving straight yet yawing faster (a 10.9 V drift was ~7 deg/s): side snag
CONTACT_SUSTAIN_S = .12         # ... for this long
CONTACT_BUMP_MS2 = 4.           # horizontal acceleration jump (gravity removed): a hit
CONTACT_STD_M = .12             # added to the pose std until the next marker fix
MAX_CONTACTS = 4                # contacts on one goal before it is skipped


def update_up(up, accel, alpha=.05):
    """Low-pass unit vertical (sensor axes) from the accelerometer (as nano_localizer)."""
    norm = math.sqrt(sum(a * a for a in accel))
    if not 7. < norm < 12.5:
        return up
    new = tuple(a / norm for a in accel)
    if up is None:
        return new
    mixed = tuple(u + alpha * (n - u) for u, n in zip(up, new))
    length = math.sqrt(sum(m * m for m in mixed))
    return tuple(m / length for m in mixed)


class ContactMonitor:
    """Pure logic: feed IMU samples and the command being driven; returns a contact kind
    ('turn_stall' | 'snag' | 'bump') once per pulse, else None."""

    def __init__(self, turn_rate_dps=None, bump_ms2=CONTACT_BUMP_MS2):
        self.turn_rate = turn_rate_dps or GoalPlanner.TURN_DEG_PER_S
        self.bump_ms2 = bump_ms2
        self.up, self.lp = None, None
        self.command, self.since, self.fired = 'stop', -math.inf, False
        self.turned, self.turn_time, self.over_since, self.last_t = 0., 0., None, None
        self.peak = dict(bump_ms2=0., rate_dps=0.)
        self.rate = None               # last yaw rate (deg/s, ccw +), for HeadingHold
        self.hold_turn_t = -math.inf   # last heading-hold correction tick: its yaw is no snag
        self.last_turn, self.grace = None, CONTACT_GRACE_S

    def start(self, command, now):
        """A new pulse (or 'stop')."""
        self.grace = CONTACT_GRACE_S
        if command in ('left', 'right'):
            if self.last_turn not in (None, command):
                self.grace = CONTACT_REVERSE_GRACE_S
            self.last_turn = command
        self.command, self.since, self.fired = command, now, False
        self.turned, self.turn_time, self.over_since = 0., 0., None
        self.peak = dict(bump_ms2=0., rate_dps=0.)

    def feed(self, now, accel, gyro):
        dt = 0. if self.last_t is None else min(max(now - self.last_t, 0.), .1)
        self.last_t = now
        self.up = update_up(self.up, accel)
        if self.up is None:
            return None
        rate = math.degrees(sum(g * u for g, u in zip(gyro, self.up)))   # yaw rate, ccw +
        self.rate = rate
        along = sum(a * u for a, u in zip(accel, self.up))
        horizontal = tuple(a - along * u for a, u in zip(accel, self.up))
        if self.lp is None:
            self.lp = horizontal
        jump = math.sqrt(sum((h - l) ** 2 for h, l in zip(horizontal, self.lp)))
        self.lp = tuple(l + .1 * (h - l) for h, l in zip(horizontal, self.lp))
        if self.command == 'stop' or self.fired or now - self.since < self.grace:
            return None
        self.peak['bump_ms2'] = max(self.peak['bump_ms2'], jump)
        self.peak['rate_dps'] = max(self.peak['rate_dps'], abs(rate))
        if self.command in ('forward', 'reverse'):
            if jump > self.bump_ms2 and now - self.hold_turn_t > HOLD_SNAG_IGNORE_S:
                return self._fire('bump')
            if abs(rate) > CONTACT_FORWARD_YAW_DPS and now - self.hold_turn_t > HOLD_SNAG_IGNORE_S:
                self.over_since = now if self.over_since is None else self.over_since
                if now - self.over_since >= CONTACT_SUSTAIN_S:
                    return self._fire('snag')
            else:
                self.over_since = None
        elif self.command in ('left', 'right'):
            self.turned += rate * dt * (1 if self.command == 'left' else -1)
            self.turn_time += dt
            if (self.turn_time >= CONTACT_SUSTAIN_S + .1
                    and self.turned < CONTACT_TURN_MIN_FRACTION * self.turn_rate * self.turn_time):
                return self._fire('turn_stall')
        return None

    def _fire(self, kind):
        self.fired = True
        return kind


HOLD_START_DEG = 4.     # forward pulse off its starting heading by this much: one turn tick
HOLD_SETTLE_S = .3      # then drive on this long before judging again: the motors lag the
                        # command, and back-to-back ticks swung the heading +-7 deg (2026-12-15
                        # 05:57 m30 run, 6-28 ticks a pulse)
HOLD_SNAG_IGNORE_S = .3 # yaw and jolt from a correction tick are no snag or bump (05:57:26 a
                        # tick read as a 4.04 m/s2 bump)


class HeadingHold:
    """IMU heading hold for forward pulses. Pure logic: feed the gyro yaw rate, ask what to
    send. The driver clamps every wheel to min_pwm 100, so a forward twist with a small
    angular part drives both wheels at 100: steering while driving is impossible. Instead,
    when the heading drifts HOLD_START_DEG off the pulse's start, the forward command is
    swapped for one in-place turn tick (~4 deg in 50 ms), then HOLD_SETTLE_S of driving.
    (2026-12-15 afternoon, new battery: forward pulses yawed ~40 deg/m to the right.)"""

    def __init__(self):
        self.start()
        self.total_ticks = 0

    def start(self):
        self.yaw, self.ticks, self.peak, self.last_tick = 0., 0, 0., -math.inf

    def feed(self, dt, rate_dps):
        if rate_dps is not None:
            self.yaw += rate_dps * dt
            self.peak = max(self.peak, abs(self.yaw))

    def command(self, base, now):
        """The command to send instead of base ('forward' may become 'left' / 'right')."""
        if base != 'forward' or now - self.last_tick < HOLD_SETTLE_S or abs(self.yaw) <= HOLD_START_DEG:
            return base
        self.last_tick = now
        self.ticks += 1
        self.total_ticks += 1
        return 'left' if self.yaw < 0 else 'right'     # yawed right (cw, -): turn left


def after_contact(pose_report, now, contact_time):
    """Pose std + CONTACT_STD_M when the robot touched something after its last marker fix."""
    p = pose_report or {}
    if contact_time is None or 'x_m' not in p or p.get('since_marker_s') is None:
        return p
    if now - p['since_marker_s'] > contact_time:
        return p                       # fixed since
    return dict(p, std_m=p.get('std_m', .05) + CONTACT_STD_M, contact=True)


class Policy:
    """Stop-and-go decisions. Pure logic: feed it times and observations, read commands."""

    # Turns: one ~30 deg pulse with /cmd_vel republished throughout, then a short settle.
    # 0.12 s pulses (~10 deg, mostly motor spin-up) each followed by a 0.3 s settle and a
    # check made turning stutter (2026-12-09: 46 such pulses per minute).
    def __init__(self, duration_s=60., forward_pulse_s=.25, turn_pulse_s=.35, settle_s=.3,
                 max_check_age_s=.5, status_timeout_s=1., image_timeout_s=3., min_battery_v=10.7,
                 max_turns_without_clear=13, max_forward_pulse_s=MAX_FORWARD_PULSE_S, forward_speed_mps=.15,
                 turn_settle_s=.2, continuous=False):
        self.turn_settle = turn_settle_s
        self.continuous, self.pulse_start, self.extended_by = continuous, -math.inf, -math.inf
        self.continuous_max_age = CONTINUOUS_MAX_AGE_S
        self.camera_wait, self.waiting_camera_since = CAMERA_WAIT_S, None
        self.on_view_in_pulse = None      # (view, age_s, extension_s or None, pulse_left_s): for the log
        self.max_forward_pulse, self.forward_speed = max_forward_pulse_s, forward_speed_mps
        self.duration, self.forward_pulse, self.turn_pulse = duration_s, forward_pulse_s, turn_pulse_s
        self.settle, self.max_check_age = settle_s, max_check_age_s
        self.status_timeout, self.image_timeout = status_timeout_s, image_timeout_s
        self.min_battery, self.max_turns = min_battery_v, max_turns_without_clear
        self.start = None
        self.command, self.until = 'stop', -math.inf
        self.stopped_at = -math.inf
        self.turn_dir, self.turns = 'left', 0
        self.last_pulse = None
        self.status, self.status_time = None, -math.inf
        self.check, self.check_time = None, -math.inf
        self.image_time = -math.inf
        self.ended = None
        self.counts = dict(forward=0, left=0, right=0, blocked=0, unknown=0)
        self.goal_turns, self.max_goal_turns = 0, 200
        self.search_turns = 0
        self.last_forward_s, self.reverses = 0., 0
        self.turn_escapes = 0
        self.contact, self.contacts = None, 0
        self.battery_samples = []
        # Patrol: called with 'no_clear_way' / 'goal_turns_exhausted'; True when the goal was
        # skipped and the run goes on (2026-12-10: no_clear_way before m23 ended the whole lap).
        self.on_stuck = None

    def _stuck(self, reason, now):
        """Skip the current goal through on_stuck, else end the run."""
        if self.on_stuck is not None and self.on_stuck(reason):
            self.turns = self.goal_turns = 0
            self.check, self.stopped_at = None, now
            return 'stop', 'goal_skipped'
        return self._end(reason)

    def begin(self, now):
        self.start, self.stopped_at, self.image_time = now, now, now

    def on_status(self, report, now):
        self.status, self.status_time = report, now

    def on_image(self, now):
        self.image_time = now

    def on_check(self, result, taken_at):
        """result from assess(); taken_at = capture time of the pair (monotonic clock)."""
        self.check, self.check_time = result, taken_at

    def _end(self, reason):
        self.ended, self.command, self.until = reason, 'stop', -math.inf
        return 'stop', reason

    def on_check_error(self, now):
        """A check raised: stop where it is and wait for a fresh view."""
        if self.command == 'forward':
            self.last_forward_s -= max(0., self.until - now)      # only what was driven
        self.command, self.until, self.stopped_at, self.check = 'stop', -math.inf, now, None
        self.counts['check_error'] = self.counts.get('check_error', 0) + 1

    def on_no_progress(self, now):
        """Marker fixes say the forward steps did not move the robot: back off as after a bump."""
        if self.contact is not None:
            return False
        self.contact = ('no_progress', 'forward')
        self.last_forward_s = 0.
        self.contacts += 1
        self.counts['no_progress'] = self.counts.get('no_progress', 0) + 1
        self.command, self.until, self.stopped_at, self.check = 'stop', -math.inf, now, None
        return True

    def on_contact(self, kind, now):
        """The IMU felt a contact during the current pulse: stop now, back off at the next step."""
        if self.command == 'stop':
            return False
        if self.command == 'forward':
            self.last_forward_s -= max(0., self.until - now)      # only what was driven
        self.contact = (kind, self.command)
        self.contacts += 1
        self.counts[kind] = self.counts.get(kind, 0) + 1
        self.command, self.until, self.stopped_at, self.check = 'stop', -math.inf, now, None
        return True

    def step(self, now):
        """Command to apply now: ('forward'|'left'|'right'|'stop', reason)."""
        if self.ended:
            return 'stop', self.ended
        if self.start is None:
            self.begin(now)
        if now - self.start >= self.duration:
            return self._end('time_limit')
        if self.status is None or now - self.status_time > self.status_timeout:
            return self._end('status_stale')
        if self.status.get('fault'):
            return self._end('fault %s' % self.status['fault'])
        battery = self.status.get('battery_voltage')
        if battery is not None:
            if battery < BATTERY_HARD_STOP_V:
                return self._end('battery %.2f V' % battery)
            average = self._battery_average(now, battery)
            if average < self.min_battery:
                return self._end('battery %.2f V' % average)
        if now - self.image_time > self.image_timeout:
            # The CSI capture dies every 10-20 min; the Nano's camera watchdog restarts it in
            # ~5-10 s. Stand still and wait for it, then go on with a fresh view.
            if now - self.image_time > self.image_timeout + self.camera_wait:
                return self._end('camera_stale')
            if self.command != 'stop' or self.waiting_camera_since is None:
                self.counts['camera_wait'] = self.counts.get('camera_wait', 0) + 1
                self.waiting_camera_since = now
            self.command, self.until, self.check, self.stopped_at = 'stop', -math.inf, None, now
            return 'stop', 'camera_wait'
        self.waiting_camera_since = None
        if self.command != 'stop':
            if now < self.until:
                # A pair taken during the pulse may stop a forward move, never start one.
                taken_in_pulse = self.check_time > (self.pulse_start if self.continuous
                                                    else self.until - self.forward_pulse)
                if (self.command == 'forward' and taken_in_pulse
                        and self.check and self.check['state'] == 'blocked'):
                    self.last_forward_s -= self.until - now      # only what was driven
                    self.command, self.stopped_at = 'stop', now
                    return 'stop', 'blocked_while_moving'
                if (self.continuous and self.command == 'forward' and taken_in_pulse and self.check
                        and self.check_time > self.extended_by):
                    self.extended_by = self.check_time
                    seconds = self._continue_s(now)
                    if self.on_view_in_pulse is not None:
                        self.on_view_in_pulse(self.check, now - self.check_time, seconds, self.until - now)
                    if seconds is not None and now + seconds > self.until:
                        self.until = now + seconds
                        self.last_forward_s = self.until - self.pulse_start
                        self.counts['continued'] = self.counts.get('continued', 0) + 1
                        return self.command, 'continued'
                return self.command, 'pulse'
            self.command, self.stopped_at = 'stop', now
            return 'stop', 'pulse_done'
        settle = self.turn_settle if self.last_pulse in ('left', 'right') else self.settle
        fresh = (self.check is not None and self.check_time >= self.stopped_at + settle
                 and now - self.check_time <= self.max_check_age)
        if self.contact is not None:
            # Back off what touched: straight back after a forward hit (the stretch just driven
            # was clear), straight ahead a little after a reverse one, a short counter-turn
            # after a pinned turn. No fresh view needed: the move retraces the last one.
            kind, was = self.contact
            self.contact = None
            if self.contacts > MAX_CONTACTS:
                self.contacts = 0
                return self._stuck('contacts', now)
            back = {'forward': 'reverse', 'reverse': 'forward', 'left': 'right', 'right': 'left'}[was]
            if back in ('forward', 'reverse'):
                seconds = REVERSE_M / self.forward_speed
                if was == 'forward':
                    seconds = max(.1, min(seconds, self.last_forward_s + REVERSE_M / self.forward_speed))
                self.last_forward_s = 0.
                return self._pulse(back, seconds, now, 'contact_' + kind)
            return self._pulse(back, .2, now, 'contact_' + kind)
        if not fresh:
            return 'stop', 'waiting_for_view'
        state = self.check['state']
        clearance = self.check.get('clearance_m')
        if (state == 'blocked' and self.last_pulse in ('forward', 'reverse') and self.last_forward_s > 0
                and clearance is not None and clearance < REVERSE_BELOW_M and self.reverses < MAX_REVERSES):
            # Stuck close in front right after driving forward: back out along the stretch just
            # driven (it was clear; there is no camera behind), at most 5-10 cm.
            self.reverses += 1
            self.counts['reverse'] = self.counts.get('reverse', 0) + 1
            seconds = min(self.last_forward_s, REVERSE_M / self.forward_speed)
            self.last_forward_s -= seconds
            return self._pulse('reverse', seconds, now, 'too_close')
        goal = self.check.get('goal')
        if goal is not None:
            if goal[0] == 'done':
                return self._end('goal_reached')
            if goal[0] == 'end':
                return self._end(goal[1])
            if goal[0] == 'wait':
                # yielding to the other robot: stand, look again
                self.counts['yield'] = self.counts.get('yield', 0) + 1
                self.turns = 0
                self.check, self.stopped_at = None, now
                return 'stop', 'yield'
            if (goal[0] == 'search' or goal[-1] == 'look') and (
                    now - self.stopped_at < SEARCH_LOOK_S or self.check_time < self.stopped_at + SEARCH_LOOK_S):
                # ... and the turn decided on a check from after the wait: one from before it
                # turned away just as the marker fix came in (2026-12-23 12:58 M27: photo at
                # 86 deg, then a sweep turn to 110 deg).
                return 'stop', 'look'
            if goal[0] == 'search':
                # Pose lost: turn on the spot looking for a marker. Its own budget: counted as
                # no_clear_way turns it gave up after 13 (~1 turn); 2026-12-16 02:33:44 the goal
                # was dropped 1 s before marker 30 came into view. The corridor ahead does not
                # matter while turning in place.
                self.turns = 0
                self.search_turns += 1
                if self.search_turns > SEARCH_MAX_TURNS:
                    self.search_turns = 0
                    return self._stuck('no_marker', now)
                self.counts['search'] = self.counts.get('search', 0) + 1
                return self._turn(self.turn_dir, self.turn_pulse, now, 'search')
            self.search_turns = 0
            if goal[0] == 'turn':
                self.goal_turns += 1
                if self.goal_turns > self.max_goal_turns:
                    return self._stuck('goal_turns_exhausted', now)
                self.counts[goal[1]] += 1
                return self._turn(goal[1], goal[2], now, 'goal_turn')
            if goal[0] == 'forward' and state == 'clear':
                self.turns = 0
                self.counts['forward'] += 1
                if self.check.get('path_forward_m') is not None:
                    # map-only room along a planned route: drive at most what it leaves free
                    seconds = min(self.max_forward_pulse, self.check['path_forward_m'] / self.forward_speed)
                else:
                    seconds = forward_pulse_s(self.check.get('clearance_m'), self.forward_pulse,
                                              self.max_forward_pulse, self.forward_speed)
                seconds = min(seconds, goal[1] / self.forward_speed)
                if self.check.get('caution'):
                    seconds = min(seconds, CAUTION_STEP_M / self.forward_speed)
                # The map route corridor (robot circle + pose std) bounds the step too: in the
                # 07:33 m22 run 'clear' steps of 0.45 m with 0.07 m route room ended too close.
                room = (self.check.get('map') or {}).get('path_clearance_m')
                if room is not None and self.check.get('path_forward_m') is None:
                    seconds = min(seconds, max(0., room - STEP_ROOM_MARGIN_M) / self.forward_speed)
                    if seconds < MIN_STEP_M / self.forward_speed:
                        self.counts['short_room'] = self.counts.get('short_room', 0) + 1
                        return self._turn(self.check.get('turn_hint') or self.turn_dir, .15, now, 'short_room')
                return self._pulse('forward', max(.1, seconds), now, 'goal_forward')
            # goal 'forward' but not clear, or 'search': fall through to the usual turn
        if state == 'clear' and goal is None:
            self.turns = 0
            self.counts['forward'] += 1
            seconds = forward_pulse_s(self.check.get('clearance_m'), self.forward_pulse,
                                      self.max_forward_pulse, self.forward_speed)
            if self.check.get('caution'):
                seconds = min(seconds, CAUTION_STEP_M / self.forward_speed)
            return self._pulse('forward', max(.1, seconds), now, 'clear')
        self.counts['blocked' if state == 'blocked' else 'unknown'] += 1
        if self.turns >= self.max_turns:
            return self._stuck('no_clear_way', now)
        if self.turns == 0 and self.check.get('turn_hint'):
            self.turn_dir = self.check['turn_hint']
        self.turns += 1
        self.counts[self.turn_dir] += 1
        return self._turn(self.turn_dir, self.turn_pulse, now, state)

    def _continue_s(self, now):
        """Seconds more of forward motion a view taken during the pulse allows, or None."""
        c, age = self.check, now - self.check_time
        goal = c.get('goal')
        if c['state'] != 'clear' or age > self.continuous_max_age or c.get('caution'):
            return None
        if goal is not None and goal[0] != 'forward':
            return None                       # a turn is due: finish the pulse, stop, look, turn
        moved = self.forward_speed * age      # driven since the pair was taken
        room = [(c.get('clearance_m') or 1.) - CONTINUOUS_STOP_M]
        if c.get('path_forward_m') is not None:
            room.append(c['path_forward_m'])
        if goal is not None:
            room.append(goal[1])
        seconds = min(CONTINUOUS_EXTEND_S, (min(room) - moved) / self.forward_speed)
        return seconds if seconds >= .1 else None

    def _battery_average(self, now, battery):
        """Mean over BATTERY_AVERAGE_S: motor load dips the reading for a moment."""
        if not self.battery_samples or self.battery_samples[-1][0] != self.status_time:
            self.battery_samples.append((self.status_time, battery))
        while self.battery_samples and self.battery_samples[0][0] < now - BATTERY_AVERAGE_S:
            self.battery_samples.pop(0)
        return sum(v for _, v in self.battery_samples) / len(self.battery_samples)

    def _turn(self, command, seconds, now, reason):
        """An in-place turn, or first a short straight move when the map says the body's swept
        circle would reach a wall (the partition end the 07:01 m22 run turned against)."""
        room = (self.check or {}).get('map') or {}
        short = room.get('turn_room_m')
        escape = room.get('turn_escape')
        if short is not None and short < 0 and escape and self.turn_escapes < MAX_TURN_ESCAPES:
            if escape == 'forward' and (self.check.get('state') != 'clear'
                                        or (self.check.get('clearance_m') or 0.) < .3):
                escape = None
            if escape:
                self.turn_escapes += 1
                self.counts['turn_escape'] = self.counts.get('turn_escape', 0) + 1
                seconds = min(TURN_ESCAPE_M, -short + .01) / self.forward_speed
                return self._pulse(escape, max(.1, seconds), now, 'turn_room')
        return self._pulse(command, seconds, now, reason)

    def _pulse(self, command, seconds, now, reason):
        if command == 'forward' and reason != 'turn_room':
            self.turn_escapes = 0
        if command == 'forward':
            self.last_forward_s, self.reverses = seconds, 0
            self.pulse_start = now
        elif command in ('left', 'right'):
            self.last_forward_s = 0.          # turned: the stretch behind is no longer straight back
        self.command, self.until = command, now + seconds
        self.last_pulse = command
        self.check = None
        return command, reason


def twist_values(command, linear=.04, angular=.5):
    """(linear.x, angular.z) for a command; same magnitudes the PC wall visits used."""
    return {'forward': (linear, 0.), 'reverse': (-linear, 0.), 'left': (0., angular),
            'right': (0., -angular)}.get(command, (0., 0.))


# ---- replay (no ROS) ---------------------------------------------------------------------
def read_calibration(path):
    """Camera-info style YAML as rtabmap-export writes it (with a %YAML:1.0 header)."""
    import yaml
    text = Path(path).read_text().split('---', 1)[-1]
    data = yaml.safe_load(text)
    return dict(p=np.asarray(data['projection_matrix']['data'], float),
                r=np.asarray(data['rectification_matrix']['data'], float))


def replay(folder, args):
    """Corridor checks and decisions on exported rectified pairs; prints timing."""
    import cv2
    folder = Path(folder)
    lefts = sorted(next(folder.glob('*_left')).glob('*.jpg')) or sorted(next(folder.glob('*_left')).glob('*.png'))
    right_dir = next(folder.glob('*_right'))
    calib = next(folder.glob('*_calib'))
    if not lefts:
        raise SystemExit('no frames in %s' % folder)
    stamp = lefts[0].stem
    geometry = so.stereo_geometry(read_calibration(calib / ('%s_left.yaml' % stamp))['p'],
                                  read_calibration(calib / ('%s_right.yaml' % stamp))['p'], np.eye(3).ravel())
    checker = so.StereoObstacle(geometry, args.camera_height, args.camera_pitch, highpass_px=args.stereo_highpass)
    times, states = [], {}
    for path in lefts[:args.replay_limit]:
        right_path = next(iter(right_dir.glob(path.stem + '.*')), None)
        if right_path is None:
            continue
        left, right = (cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in (path, right_path))
        t0 = monotonic()
        disparity = checker.filtered_disparity(left, right)
        xyz, _, _ = so.points_from_disparity(disparity, geometry)
        result = assess(xyz, args.camera_height, geometry['baseline'] / 2, args.check_distance, args.camera_pitch)
        times.append(monotonic() - t0)
        states[result['state']] = states.get(result['state'], 0) + 1
        print(json.dumps(dict(frame=path.stem, state=result['state'], clearance_m=result['clearance_m'],
                              turn_hint=result['turn_hint'], side_points=result['side_points'],
                              ms=round(times[-1] * 1000))), flush=True)
    print(json.dumps(dict(frames=len(times), states=states, median_ms=round(1000 * float(np.median(times))),
                          max_ms=round(1000 * max(times)))), flush=True)


# ---- ROS node ----------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--execute', action='store_true', help='enable the motors and drive')
    parser.add_argument('--duration', type=float, default=60.)
    parser.add_argument('--check-distance', type=float, default=.5)
    parser.add_argument('--forward-pulse', type=float, default=.25)
    parser.add_argument('--turn-pulse', type=float, default=.35, help='s per turn pulse (~30 deg)')
    parser.add_argument('--settle', type=float, default=.3)
    parser.add_argument('--min-battery', type=float, default=10.7)
    parser.add_argument('--camera-height', type=float, default=.103)
    parser.add_argument('--partition-height', type=float, default=.2,
                        help='height of the white partitions (m), for the floor-line wall model')
    parser.add_argument('--goal-marker', type=int, default=None,
                        help='drive to a viewpoint 0.8 m in front of this marker (room_walls.json markers)')
    parser.add_argument('--patrol', default=None,
                        help="goals in order, e.g. 'm24,m25,m22,m23,0.5:0.2' (mN: viewpoint of marker N; x:y)")
    parser.add_argument('--laps', type=int, default=1, help='patrol rounds before stopping')
    parser.add_argument('--goal-timeout', type=float, default=90., help='s before a goal is skipped')
    parser.add_argument('--contact-bump', type=float, default=CONTACT_BUMP_MS2,
                        help='m/s^2 horizontal acceleration jump taken as a hit (IMU contact check)')
    parser.add_argument('--no-contact', action='store_true', help='do not stop on IMU contacts (still logged)')
    parser.add_argument('--no-floor-end', action='store_true', help='no floor-colour obstacle check')
    parser.add_argument('--no-yield', action='store_true', help='do not wait for the other robot')
    parser.add_argument('--no-side-spot', action='store_true',
                        help='a standing robot on the goal: wait, do not stop beside it')
    parser.add_argument('--no-moving', action='store_true',
                        help='no moving-object tracking: everything seen is marked, no waiting for it')
    parser.add_argument('--no-peer', action='store_true', help='ignore the other robot (/nano/peer_json)')
    parser.add_argument('--no-avoid', action='store_true', help='do not mark camera obstacles on the route map')
    parser.add_argument('--no-depth-avoid', action='store_true',
                        help='mark obstacles only when the corridor ahead is blocked, not every check')
    parser.add_argument('--no-heading-hold', action='store_true', help='forward pulses without IMU heading hold')
    parser.add_argument('--room', type=Path, default=Path(__file__).resolve().parent / 'room_walls.json',
                        help='surveyed walls (map frame) for the map clearance check; "none" to skip')
    parser.add_argument('--wall-scale', type=float, default=1., help='image scale for the wall model')
    parser.add_argument('--camera-pitch', type=float, default=so.DEFAULT_PITCH_DEG)
    parser.add_argument('--pose-hint', type=lambda t: tuple(float(v) for v in t.split(',')), default=None,
                        help="'x,y,yaw_deg' where the robot was put by hand: stands in for a marker fix from "
                             "before the run (std %.1f m + %.1f/m, at most %.1f m driven) until a new fix"
                             % (HINT_STD_M, HINT_STD_PER_M, HINT_BUDGET_M))
    parser.add_argument('--hint-std', type=float, default=HINT_STD_M,
                        help='std (m) of the --pose-hint at the start: the map check keeps 2 std off the walls '
                             '(0.2 left no heading free in the 1.5 m home room)')
    parser.add_argument('--hint-budget', type=float, default=HINT_BUDGET_M,
                        help='m driven on --pose-hint before it is spent (a room without markers: its size)')
    parser.add_argument('--skip-stereo-check', action='store_true',
                        help='drive although the startup stereo row alignment check fails')
    parser.add_argument('--continuous', action='store_true',
                        help='check in a thread while driving; clear views extend forward pulses')
    parser.add_argument('--no-laptop', action='store_true',
                        help='always check the images here (ignore %s from scripts/laptop_check.py)' % LAPTOP_TOPIC)
    parser.add_argument('--raw', action='store_true', help='use image_raw instead of the JPEG /compressed topics')
    parser.add_argument('--replay', type=Path, help='exported stereo frames folder (no ROS, no motors)')
    parser.add_argument('--replay-limit', type=int, default=1000)
    parser.add_argument('--log', type=Path, default=Path.home() / 'nano_autonomy_logs' /
                        ('autonomy-%s.jsonl' % datetime.now().strftime('%Y%m%d-%H%M%S')))
    parser.add_argument('--stereo-highpass', type=float, default=0.,
                        help='match the stereo pair high-passed with this blur sigma (px, 20 = plan #1; 0 off)')
    parser.add_argument('--near-guard', action='store_true',
                        help="no 'clear' when something nearer than the stereo range fills the corridor")
    args = parser.parse_args()
    so.NEAR_GUARD = args.near_guard
    if args.replay:
        return replay(args.replay, args)

    import cv2
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    policy = Policy(args.duration, args.forward_pulse, args.turn_pulse, args.settle, min_battery_v=args.min_battery,
                    continuous=args.continuous)
    import threading
    policy_lock = threading.Lock()
    policy.on_view_in_pulse = lambda view, age, extend, left: record(
        'view_in_pulse', state=view.get('state'), source=view.get('source'), goal=view.get('goal'),
        clearance_m=view.get('clearance_m'), path_forward_m=view.get('path_forward_m'),
        age_s=round(age, 2), extend_s=extend and round(extend, 2), pulse_left_s=round(left, 2))
    try:
        # Keep the context alive on Ctrl+C / SIGINT so the finally block can still send a
        # zero /cmd_vel and disable the motors (with rclpy's handler both failed:
        # "publisher's context is invalid", 2026-12-10 16:11 stop test).
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = rclpy.create_node('nano_autonomy')
    cmd_pub = node.create_publisher(Twist, '/cmd_vel', 1)
    status_pub = node.create_publisher(String, '/nano/autonomy_status', 10)
    status_pub_patrol = node.create_publisher(String, '/nano/patrol_status', 10)
    avoid_pub = node.create_publisher(String, '/nano/avoid_json', 10)   # marks + route for the web map
    depth_pub = node.create_publisher(Image, '/stereo/depth', 1)        # 32FC1 metres, half size
    depth_info_pub = node.create_publisher(CameraInfo, '/stereo/depth/camera_info', 1)
    scan_pub = node.create_publisher(LaserScan, '/nano/obstacle_scan', 1)
    depth_color_pub = node.create_publisher(CompressedImage, '/stereo/depth_color/compressed', 1)
    enable = node.create_client(SetBool, '/jetbot/enable')
    args.log.parent.mkdir(parents=True, exist_ok=True)
    log = open(str(args.log), 'a')
    walls = [] if str(args.room) == 'none' else load_room(args.room)
    planner = None
    markers = json.loads(Path(args.room).read_text()).get('markers', {}) if str(args.room) != 'none' else {}
    if args.goal_marker is not None and args.patrol:
        raise SystemExit('--goal-marker or --patrol, not both')
    goals = parse_goals(args.patrol, markers) if args.patrol else (
        [('marker', args.goal_marker)] if args.goal_marker is not None else [])
    patrol = dict(index=0, laps=0, since=None, snapshot=None)
    hint_pose = HintPose(args.pose_hint, args.hint_budget, args.hint_std) if args.pose_hint else None
    hint_look = {}
    photo_dir = args.log.parent / ('patrol-' + args.log.stem.split('-', 1)[-1])

    def goal_target():
        kind, value = goals[patrol['index']]
        if kind == 'marker':
            return dict(marker=markers[str(value)])
        faced = faced_marker(value, markers)
        face = None if faced is None or str(faced) not in markers else (markers[str(faced)]['x_m'], markers[str(faced)]['y_m'])
        return dict(point=value[:2], heading_deg=value[2] if len(value) == 3 else None, face_xy=face)

    def next_goal(pose, result):
        """Record the goal's result, move to the next one; True when the patrol is over."""
        kind, value = goals[patrol['index']]
        record('goal_' + result, goal=[kind, value], lap=patrol['laps'],
               pose=None if pose is None else [round(pose[0], 3), round(pose[1], 3), round(math.degrees(pose[2]), 1)])
        patrol['index'] += 1
        patrol['since'] = None
        policy.contacts = 0
        if patrol['index'] == len(goals):
            patrol['index'], patrol['laps'] = 0, patrol['laps'] + 1
            if patrol['laps'] >= args.laps:
                return True
        planner.set_goal(**goal_target())
        # Marks stay (MARK_KEEP_S) for the next goals; drop them only if they close it off.
        if pose is not None and planner.extra.any() and planner.plan(axle_pose(pose)[:2])[1] > planner.REACHED_M:
            planner.clear_marks()
            record('avoid_cleared', miss_m=None, why='next_goal')
        blocked_spots.clear()
        patrol['side'] = None
        return False

    if goals:
        planner = GoalPlanner(walls, **goal_target())
    blocked_spots = []

    def skip_goal(reason):
        """Policy.on_stuck: skip the goal that could not be reached; False ends the run."""
        if not goals:
            return False
        p = s['pose'] or {}
        pose = (p['x_m'], p['y_m'], math.radians(p['yaw_deg'])) if 'x_m' in p else None
        return not next_goal(pose, 'skipped_' + reason)
    policy.on_stuck = skip_goal

    def remember_marks(xy):
        """Where things were marked, kept CAUTION_KEEP_S even if the marks are cleared."""
        marks = s.setdefault('recent_marks', collections.deque(maxlen=400))
        now = monotonic()
        for x, y in xy:
            marks.append((now, float(x), float(y)))

    def goal_advice(pose_report, pose_age, state, camera_blocked=None, obstacle_xz=None):
        """Planner advice for this check, or ('search',) when the pose is not trusted."""
        if patrol.get('over'):
            # Over: more checks come in before the policy ends the run, and each counted another
            # lap with its photo (2026-12-23 12:36: 12 'reached' in one second).
            return patrol['over']
        p = pose_report or {}
        std_limit = pose_std_limit(p, planner.goal, s['walls'])
        if patrol.get('side') is not None:
            std_limit = max(std_limit, SIDE_SPOT_MAX_STD_M)
        if not pose_trusted(p, pose_age, std_limit):
            if 'x_m' in p and p.get('std_m', 1.) <= RELOOK_MAX_STD_M and pose_age <= MAP_MAX_AGE_S:
                # Just past the limit after a fix: turn to a marker the camera could read
                # instead of a full search turn.
                look = marker_to_look_at((p['x_m'], p['y_m'], math.radians(p['yaw_deg'])), markers, s['walls'])
                if look and abs(look[1]) > LOOK_FACING_DEG:
                    return ('turn', 'left' if look[1] > 0 else 'right',
                            min(.35, max(.1, abs(look[1]) / GoalPlanner.TURN_DEG_PER_S)), 'look')
            return ('search',)
        pose = (p['x_m'], p['y_m'], math.radians(p['yaw_deg']))
        now = monotonic()
        if patrol['since'] is None:
            patrol['since'] = now
            # Time for this goal grows with the route: 22 -> 23 (~3 m round the partition)
            # timed out at 90 s while still making progress (2026-12-11 07:26).
            route, _ = planner.plan(axle_pose(pose)[:2])
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(route, route[1:]))
            patrol['timeout'] = max(args.goal_timeout, min(GOAL_TIMEOUT_CAP_S, 60. + 60. * length))
            record('goal_timeout', route_m=round(length, 2), timeout_s=round(patrol['timeout']))
        if now - patrol['since'] > patrol.get('timeout', args.goal_timeout):
            if next_goal(pose, 'skipped_timeout'):
                return ('end', 'goal_skipped_timeout')
            patrol['since'] = now
        if p.get('source') == 'hint':
            # On the hint: turn to a marker the camera could read, once per LOOK_AGAIN_M.
            look = marker_to_look_at(pose, markers, s['walls'])
            spot = hint_look.get('spot')
            if look and (spot is None or math.hypot(pose[0] - spot[0], pose[1] - spot[1]) > LOOK_AGAIN_M):
                if abs(look[1]) > LOOK_FACING_DEG:
                    return ('turn', 'left' if look[1] > 0 else 'right',
                            min(.35, max(.1, abs(look[1]) / GoalPlanner.TURN_DEG_PER_S)), 'look')
                hint_look['spot'] = pose[:2]
                record('hint_look', marker=look[0], pose=[round(v, 3) for v in pose[:2]])
        kind, value = goals[patrol['index']]
        target = value if kind == 'marker' else faced_marker(value, markers)
        # At a side spot the robot standing on the goal hides the marker: the photo is taken
        # from there without it (2026-12-23 17:22-17:25: the TurtleBot in front of M30).
        target_seen = target is None or patrol.get('side') is not None or (
            str(p.get('marker_id')) == str(target) and p.get('since_marker_s', 99.) < 2.)
        axle = axle_pose(pose)
        # Another robot on the same map (the TurtleBot, via the laptop bridge): its footprint
        # and its lidar points are obstacles for the route while fresh.
        # Lidar points change every scan and each change costs a new A* search (~1 s here):
        # refresh every PEER_REFRESH_S, or at once when a robot moved or (dis)appeared.
        peer = s.get('peer') if monotonic() - s.get('peer_time', -1e9) <= PEER_FRESH_S and not args.no_peer else None
        robots = (peer or {}).get('robots', [])
        s['peer_still_now'] = peer_still_s(s, monotonic(), robots)
        if (robots and goals and patrol.get('side') is None and not args.no_side_spot
                and s['peer_still_now'] >= PEER_STILL_S):
            # A standing robot on the goal (the TurtleBot parked at M30, 2026-12-23: we waited
            # 4 min): take the spot SIDE_SPOT_M beside it, facing the goal's marker.
            gx, gy = planner.goal
            on_goal = [r for r in robots
                       if math.hypot(r['x'] - gx, r['y'] - gy) < r.get('radius_m', .22) + PEER_ROUTE_PAD_M + planner.RADIUS_M]
            if on_goal:
                # SIDE_SPOT_M beside where the robot actually stands, not beside the goal point
                # (2026-12-23: the TurtleBot parks off the point; the user asked for 60 cm from it).
                blocker = min(on_goal, key=lambda r: math.hypot(r['x'] - gx, r['y'] - gy))
                if kind == 'marker':
                    m = markers[str(value)]
                    heading = math.radians(m['normal_yaw_deg']) + math.pi
                else:
                    heading = math.radians(value[2]) if len(value) == 3 else pose[2]
                spot = pick_side_spot(planner, (blocker['x'], blocker['y']), heading, robots, axle[:2])
                if spot is None:
                    if not patrol.get('side_none'):
                        patrol['side_none'] = True
                        record('side_spot_none', goal=[round(gx, 3), round(gy, 3)])
                else:
                    if target is not None and str(target) in markers:
                        m = markers[str(target)]
                        face = math.degrees(math.atan2(m['y_m'] - spot[1], m['x_m'] - spot[0]))
                    else:
                        face = math.degrees(heading)
                    patrol['side'], patrol['side_none'] = spot, False
                    planner.set_goal(point=spot, heading_deg=round(face, 1),
                                     face_xy=None if target is None or str(target) not in markers else
                                     (markers[str(target)]['x_m'], markers[str(target)]['y_m']))
                    s['peer_applied'] = None          # the robot on the old goal is an obstacle now
                    record('side_spot', goal=[round(gx, 3), round(gy, 3)], spot=list(spot), heading_deg=round(face, 1),
                           from_robot_m=round(math.hypot(spot[0] - blocker['x'], spot[1] - blocker['y']), 3),
                           robots=[[r.get('x'), r.get('y')] for r in robots])
        last = s.get('peer_applied')
        moved = last is None or len(last[1]) != len(robots) or any(
            math.hypot(a['x'] - b['x'], a['y'] - b['y']) > .1 for a, b in zip(last[1], robots))
        if moved or monotonic() - last[0] > PEER_REFRESH_S:
            s['peer_applied'] = (monotonic(), robots)
            # A robot standing on our goal (it is about to leave: the TurtleBot at M28 while we
            # are sent there) would make the goal unreachable, and A* over the whole grid took
            # ~9.5 s a check (2026-12-15 07:39-07:41, checks every 21 s). Leave it and its points
            # off the route map; route_conflict still stops us short of its body.
            gx, gy = planner.goal
            on_goal = lambda x, y, r=0.: math.hypot(x - gx, y - gy) < r + PEER_GOAL_CLEAR_M
            # A robot whose padded, inflated disk covers the goal blocks it too (2026-12-22 16:35:
            # TurtleBot 0.49 m from M30: every check searched the whole grid, ~5 s, goal skipped).
            route_robots = [r for r in robots if not on_goal(
                r['x'], r['y'], r.get('radius_m', .22) + PEER_ROUTE_PAD_M + planner.RADIUS_M - PEER_GOAL_CLEAR_M + .02)]
            pts = [tuple(q) for q in (peer or {}).get('pts', ()) if not on_goal(q[0], q[1])]
            if planner.set_peer(route_robots, pts, keep_clear=axle[:2]) and moved:
                record('peer_update', robots=[[r.get('x'), r.get('y')] for r in robots],
                       points=len((peer or {}).get('pts', [])))
        if planner.expire_marks():
            record('avoid_expired')
        if robots:
            # The other robot is not a standing obstacle: where it stood comes off the route map
            # (its body is on it through set_peer while it is there).
            trail = s.setdefault('peer_trail', [])
            trail.append((monotonic(), [(b['x'], b['y'], b.get('radius_m', .22)) for b in robots]))
            trail[:] = [t for t in trail if monotonic() - t[0] <= PEER_TRAIL_S]
            gone = sum(planner.clear_near([(bx, by)], br + PEER_MARK_PAD_M)
                       for _, bs in trail[-1:] + trail[:-1:5] for bx, by, br in bs)
            if gone:
                record('peer_marks_cleared', cells=gone)
        mv = s.get('moving')
        if mv and mv[1] and not args.no_moving and monotonic() - mv[0] <= MOVING_KEEP_S:
            # Marked before it was known to move (feet crossing, 2026-12-18 12:30): its trail
            # comes off the route map, else the route bends round where it walked.
            trail = [(h[1], h[2]) for tr in mv[1] for h in tr['hist']]
            radius = max(tr.get('size', .1) for tr in mv[1]) + MOVING_RADIUS_PAD_M + planner.GRID_M
            gone = planner.clear_near(trail, radius)
            if gone:
                record('moving_marks_cleared', cells=gone)
        room_hit = s.pop('room_mark', None)
        if room_hit is not None and not args.no_avoid:
            saved = (planner.extra.copy(), planner.extra_t.copy(), planner.extra_first.copy(),
                     planner.sticky.copy(), planner.held.copy())
            planner.block_ahead(axle_pose(room_hit), distance_m=ROBOT_RADIUS_M + .1, width_m=.26)
            if planner.plan(axle[:2])[1] > planner.REACHED_M:
                planner.extra, planner.extra_t, planner.extra_first, planner.sticky, planner.held = saved
                planner._inflate()
                planner.last_route = None
                record('short_room_mark_dropped', pose=[round(v, 3) for v in room_hit])
            else:
                record('short_room_marked', pose=[round(v, 3) for v in room_hit])
        hit = s.pop('contact_mark', None)
        if hit is not None and not args.no_avoid:
            # Bumped into something driving forward (a plain box stereo could not range,
            # 2026-12-15 06:03): it is right in front of where the bump happened; a swipe
            # (yawed off by a front corner) leaves it ahead on that side.
            side = hit[3] if len(hit) > 3 else 0.
            planner.block_ahead(axle_pose(hit[:3]), distance_m=ROBOT_RADIUS_M + .06,
                                width_m=.26 if not side else .16, right_m=.1 * side)
            record('avoid_contact_marked', pose=[round(v, 3) for v in hit])
            hx, hy, hyaw = axle_pose(hit[:3])
            remember_marks([(hx + (ROBOT_RADIUS_M + .06) * math.cos(hyaw), hy + (ROBOT_RADIUS_M + .06) * math.sin(hyaw))])
            advice = planner.advise(axle)
        else:
            advice = planner.advise(axle)
        depth_xz = s.get('depth_xz')
        if depth_xz and monotonic() - s.get('depth_mark_time', -math.inf) < DEPTH_MARK_EVERY_S:
            depth_xz = None              # kept for the next turn of the window
        elif depth_xz:
            s['depth_xz'], s['depth_mark_time'] = None, monotonic()
        free_line = s.pop('free_line', None)
        if p.get('camera_stale_s', 99.) < STALE_CAMERA_S:
            depth_xz = free_line = None  # the view lags the pose: marks would land elsewhere
        if (free_line and not args.no_avoid and p.get('std_m', 1.) <= MARK_MAX_STD_M
                and planner.extra.any()):
            gone = planner.clear_seen(centreline_pose(pose), free_line)
            if gone:
                record('marks_seen_free', cells=gone, pose=[round(pose[0], 3), round(pose[1], 3),
                                                            round(math.degrees(pose[2]), 1)])
                advice = planner.advise(axle)
        if depth_xz and not args.no_avoid and not args.no_depth_avoid and p.get('std_m', 1.) <= MARK_MAX_STD_M:
            # Depth avoidance: what stands within 1 m, beside the way too, goes on the route map.
            depth_xz = depth_off_walls(centreline_pose(pose), depth_xz, s['walls'])
            depth_xz = drop_near_robots(depth_xz, centreline_pose(pose), robots)
            new = planner.mark_seen(centreline_pose(pose), depth_xz)
            if new:
                if planner.plan(axle[:2])[1] > planner.REACHED_M:
                    planner.drop_last_marks()   # only these closed the way: keep the older ones
                    record('avoid_dropped', cells=new, why='depth')
                else:
                    cx, cy, cyaw = centreline_pose(pose)
                    map_xy = [[round(cx + f * math.cos(cyaw) + r * math.sin(cyaw), 3),
                               round(cy + f * math.sin(cyaw) - r * math.cos(cyaw), 3)] for r, f in depth_xz]
                    record('depth_marked', cells=new,
                           pose=[round(pose[0], 3), round(pose[1], 3), round(math.degrees(pose[2]), 1)],
                           map_xy=map_xy)
                    remember_marks(map_xy)
                    s['mark_frame'] = True       # keep the pair: what the web map's red points came from
                advice = planner.advise(axle)
        if (advice[0] == 'forward' and camera_blocked and obstacle_xz and not args.no_avoid
                and p.get('std_m', 1.) <= MARK_MAX_STD_M and p.get('camera_stale_s', 99.) >= STALE_CAMERA_S):
            # Avoidance: put what the camera sees on the planner's map at once and route round
            # it (before: turn away, and only after 3 blocks on one spot a fixed 0.3 m patch).
            new = planner.mark_seen(centreline_pose(pose), drop_near_robots(obstacle_xz, centreline_pose(pose), robots))
            _, miss = planner.plan(axle[:2])
            if miss > planner.REACHED_M:
                planner.drop_last_marks()        # these marks closed the way: drop them, keep the old rules
                record('avoid_dropped', cells=new, miss_m=round(miss, 2))
            else:
                record('avoid_marked', cells=new, points=len(obstacle_xz),
                       pose=[round(pose[0], 3), round(pose[1], 3), round(math.degrees(pose[2]), 1)])
                cx, cy, cyaw = centreline_pose(pose)
                remember_marks([(cx + f * math.cos(cyaw) + r * math.sin(cyaw),
                                 cy + f * math.sin(cyaw) - r * math.cos(cyaw)) for r, f in obstacle_xz])
                advice = planner.advise(axle)
                if advice[0] == 'forward':
                    advice = ('turn', 'left' if (sum(a for a, _ in obstacle_xz) > 0) else 'right', .2)
        if advice[0] == 'forward' and peer and not args.no_yield:
            # Yield to the other robot: wait where our next metre meets its route or body;
            # after YIELD_MAX_S, route round its route band if that leaves a way.
            route = ((getattr(planner, 'last_route', None) or (([], 0.), None))[0][0])
            meet = route_conflict(route, peer.get('robots', []), peer.get('route', []))
            if meet is not None and same_spots(s.get('detour_peer'), peer.get('robots', [])):
                # Already routed round it where it stands: the route keeps the planner's 9 cm off
                # its body, the yield check wants 15 cm, and each check yielded and detoured again
                # (2026-12-23 15:08: 28 times in 2 s). Follow the detour while it stays put.
                meet = None
            elif meet is not None:
                s['detour_peer'] = None
            if meet is None:
                if s.get('yield_since') is not None:
                    record('yield_end', waited_s=round(monotonic() - s['yield_since'], 1))
                s['yield_since'] = None
                s['yield_no_way'] = False
            else:
                if s.get('yield_since') is None:
                    s['yield_since'] = s['yield_last'] = monotonic()
                    record('yield_start', meet_m=meet, peer=[[r.get('x'), r.get('y')] for r in peer.get('robots', [])])
                waited = monotonic() - s['yield_since']
                if patrol['since'] is not None and waited <= PEER_GOAL_WAIT_S:
                    # waiting does not count against the goal's time (up to PEER_GOAL_WAIT_S)
                    patrol['since'] += monotonic() - s.get('yield_last', monotonic())
                s['yield_last'] = monotonic()
                detour = None
                still = s.get('peer_still_now', 0.)
                if waited > YIELD_MAX_S or still >= PEER_STILL_S:
                    # A standing peer's route is not where it goes: route round its body only.
                    band = [] if still >= PEER_STILL_S else [tuple(q) for q in peer.get('route', [])]
                    planner.set_peer(peer.get('robots', []), [tuple(q) for q in peer.get('pts', [])] + band,
                                     keep_clear=axle[:2])
                    s['peer_applied'] = (monotonic(), peer.get('robots', []))
                    _, miss = planner.plan(axle[:2])
                    new_route = ((getattr(planner, 'last_route', None) or (([], 0.), None))[0][0])
                    if miss <= planner.REACHED_M and route_conflict(new_route, peer.get('robots', []), []) is None:
                        detour = planner.advise(axle)
                        record('yield_detour', waited_s=round(waited, 1), peer_still_s=round(still, 1))
                        s['yield_since'] = None
                        if still >= PEER_STILL_S:
                            s['detour_peer'] = [(r['x'], r['y']) for r in peer.get('robots', [])]
                    elif not s.get('yield_no_way'):
                        # No way round that keeps clear of it (the goal is beside it): wait, do not
                        # creep in (2026-12-22 16:20: 82 detours in 30 s, then touched it).
                        s['yield_no_way'] = True
                        record('yield_no_way', waited_s=round(waited, 1), peer_still_s=round(still, 1))
                if detour is not None:
                    advice = detour
                else:
                    advice = ('wait', meet)
        mv = s.get('moving')
        movers = mv[1] if mv and not args.no_moving and monotonic() - mv[0] <= MOVING_KEEP_S else []
        meet = None
        if advice[0] == 'forward' and movers:
            route = ((getattr(planner, 'last_route', None) or (([], 0.), None))[0][0])
            meet = route_conflict(route, MovingTracker.as_robots(movers), [])
        if meet is None:
            if s.get('moving_wait_since') is not None:
                record('moving_wait_end', waited_s=round(monotonic() - s['moving_wait_since'], 1))
            s['moving_wait_since'] = None
        else:
            # Something moving crosses our next metre: stand and let it pass.
            if s.get('moving_wait_since') is None:
                s['moving_wait_since'] = s['moving_wait_last'] = monotonic()
                record('moving_wait_start', meet_m=meet,
                       objects=[[round(tr['hist'][-1][1], 3), round(tr['hist'][-1][2], 3)] for tr in movers])
            waited = monotonic() - s['moving_wait_since']
            if patrol['since'] is not None:      # waiting does not count against the goal's time
                patrol['since'] += monotonic() - s.get('moving_wait_last', monotonic())
            s['moving_wait_last'] = monotonic()
            if waited > MOVING_WAIT_MAX_S:
                # It does not leave: from now on it is standing (marked, routed round).
                s['moving_tracker'].freeze(movers)
                s['moving'] = None
                s['moving_wait_since'] = None
                record('moving_wait_giveup', waited_s=round(waited, 1))
            else:
                advice = ('wait', meet)
        if advice[0] == 'done' and (advice[1] or 0.) > planner.REACHED_M:
            # At the reachable cell nearest the goal, not at the goal: the marks closed the way.
            # This was counted as reached (2026-12-16 home run: 'done' 2.16 m short, 4 laps
            # 'reached' on the spot). Turn and look again; the turn limits end the run.
            if patrol.get('unreachable_since') is None:
                patrol['unreachable_since'] = monotonic()
                record('goal_unreachable', miss_m=advice[1], x_m=round(pose[0], 3), y_m=round(pose[1], 3))
            if monotonic() - patrol['unreachable_since'] >= UNREACHABLE_LOOK_S:
                # Turned and looked this long, still no way (2026-12-16 box run: 2 min of
                # turning on the spot). Counted in time: checks come ~15 a second.
                record('goal_unreachable_end', miss_m=advice[1], looked_s=round(monotonic() - patrol['unreachable_since'], 1))
                with policy_lock:
                    policy._stuck('goal_unreachable', monotonic())
                patrol['unreachable_since'] = None
            advice = ('turn', 'left', .3)
        elif advice[0] != 'done' and planner.plan(axle[:2])[1] <= planner.REACHED_M:
            # A route to the goal again. While it stays shut, turning toward the nearest
            # reachable cell does not restart the look (2026-12-16 home run: 'unreachable'
            # 21 times in 85 s, never given up).
            patrol['unreachable_since'] = None
        if advice[0] == 'done' and not target_seen:
            # At the viewpoint without the marker in view: sweep left and right, wider each time
            # (the heading itself may be what is off), until the marker fix.
            # Each step stands SEARCH_LOOK_S first ('look'): the localizer needs ~1 s of steady
            # view. 2026-12-23 11:26 m28 run swept left/right 40 s with marker 28 in view at
            # 0.84 m, rejected 'moving' every time.
            n = patrol['look_n'] = patrol.get('look_n', -1) + 1
            advice = ('turn', 'left' if n % 2 == 0 else 'right', min(.35, .1 * (n + 1)), 'look')
        elif advice[0] == 'done':
            patrol['look_n'] = -1
        if advice[0] == 'done':
            patrol['snapshot'] = '%s%s-lap%d%s' % (kind[0], value if kind == 'marker' else '%.2f_%.2f' % value[:2],
                                                    patrol['laps'], '-side' if patrol.get('side') else '')
            if next_goal(pose, 'reached'):
                patrol['over'] = advice
                return advice                        # patrol over: the policy ends the run
            advice = planner.advise(axle)
            if advice[0] == 'done':                  # the next goal is this same spot
                advice = ('turn', 'left', .1)
        if camera_blocked is None:
            camera_blocked = state == 'blocked'
        if advice[0] == 'forward' and camera_blocked:
            # only what a camera saw: a map-only block is a wall the planner already knows
            # One entry per BLOCKED_SPOT_GAP_S: with laptop checks (~15/s) three came in 0.2 s and
            # marked the way beside the robot after one glance (2026-12-16 home box runs).
            if monotonic() - patrol.get('spot_time', -math.inf) >= BLOCKED_SPOT_GAP_S:
                blocked_spots.append(axle)
                patrol['spot_time'] = monotonic()
            near = [q for q in blocked_spots if math.hypot(q[0] - axle[0], q[1] - axle[1]) < .15]
            if len(near) >= 3:
                planner.block_ahead(axle, distance_m=.3 + LENS_AHEAD_OF_AXLE_M)
                record('goal_blocked_spot', x_m=round(pose[0], 3), y_m=round(pose[1], 3))
                blocked_spots.clear()
        return advice

    map_spots = []

    def map_blocked_route(p):
        """The map check keeps 2 pose std + PATH_MARGIN_M off the walls, the planner only
        RADIUS_M: on a poor pose the route can run where the check never lets it (2026-12-16
        home run, std 0.11: up beside the box toward the cabinet, right/left for 22 s). After
        MAP_SPOT_COUNT blocks on one spot, mark the way ahead on the planner's map: it then
        routes elsewhere (the other side of the box) or gives the goal up."""
        if monotonic() - patrol.get('map_spot_time', -math.inf) < BLOCKED_SPOT_GAP_S:
            return
        patrol['map_spot_time'] = monotonic()
        axle = axle_pose((p['x_m'], p['y_m'], math.radians(p['yaw_deg'])))
        map_spots.append(axle)
        near = [q for q in map_spots if math.hypot(q[0] - axle[0], q[1] - axle[1]) < .15]
        if len(near) >= MAP_SPOT_COUNT:
            planner.block_ahead(axle, distance_m=.3 + LENS_AHEAD_OF_AXLE_M)
            record('goal_map_blocked_spot', x_m=p['x_m'], y_m=p['y_m'], yaw_deg=p['yaw_deg'])
            map_spots.clear()

    s = dict(walls=walls, infos={}, frames={}, rectifier=None, checker=None, geometry=None, pose=None, last=None, pulses=[],
             check_ms=[], decision=None, blocked_saved=0, moving_saved=0, mark_saved=0, pose_time=None,
             pose_hist=collections.deque(maxlen=60), frame_log=dict(left=collections.deque(maxlen=FRAME_KEEP),
                                                                   right=collections.deque(maxlen=FRAME_KEEP)),
             laptop=collections.deque(maxlen=10), laptop_time=-math.inf, check_source=None)
    laptop_lock = threading.Lock()

    record_lock = threading.Lock()

    def record(event, **fields):
        with record_lock:
            _record(event, **fields)

    def _record(event, **fields):
        line = json.dumps(dict(time_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ'),
                               event=event, **fields), ensure_ascii=False)
        log.write(line + '\n')
        log.flush()
        print(line, flush=True)

    def on_info(side, message):
        if side not in s['infos']:
            s['infos'][side] = dict(k=list(message.k), d=list(message.d), r=list(message.r), p=list(message.p),
                                    size=(message.width, message.height))

    def to_color(message):
        if isinstance(message, CompressedImage):
            return cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        if message.encoding == 'mono8':
            return cv2.cvtColor(rows[:, :message.width], cv2.COLOR_GRAY2BGR)
        color = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
        return color if message.encoding == 'bgr8' else cv2.cvtColor(color, cv2.COLOR_RGB2BGR)

    def to_gray(message):
        if isinstance(message, CompressedImage):
            return cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        if message.encoding == 'mono8':
            return rows[:, :message.width]
        color = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
        return cv2.cvtColor(color, cv2.COLOR_BGR2GRAY if message.encoding == 'bgr8' else cv2.COLOR_RGB2GRAY)

    def on_image(side, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        s['frames'][side] = entry = (stamp, monotonic(), message)
        with laptop_lock:
            s['frame_log'][side].append(entry)
        policy.on_image(monotonic())
        if side == 'left' and not args.no_contact:
            check_face(message)

    def check_face(message):
        """Pressed against a flat face while driving forward (FACE_*): stop, back off, mark ahead."""
        now = monotonic()
        if policy.command != 'forward' or now - (policy.pulse_start or now) < FACE_AFTER_S:
            s['face_views'] = 0
            return
        if now - s.get('face_time', -math.inf) < FACE_GAP_S:
            return
        s['face_time'] = now
        try:
            if isinstance(message, CompressedImage):
                gray = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_8)
            else:
                gray = to_gray(message)
            spread = face_spread(gray)
        except Exception:          # never stop the image feed over this
            return
        s['face_views'] = s.get('face_views', 0) + 1 if spread < FACE_RANGE else 0
        if s['face_views'] < FACE_VIEWS:
            return
        s['face_views'] = 0
        pose = s['pose'] or {}
        record('face_blocked', spread=round(spread, 1), after_s=round(now - policy.pulse_start, 2),
               pose=[pose.get('x_m'), pose.get('y_m'), pose.get('yaw_deg')])
        with policy_lock:
            stopped = policy.on_contact('face', now)
        if stopped:
            s['contact_time'] = now
            if args.execute:
                cmd_pub.publish(Twist())
            if 'x_m' in pose:
                s['contact_mark'] = (pose['x_m'], pose['y_m'], math.radians(pose['yaw_deg']), 0.)

    def on_status(message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if isinstance(report, dict):
            policy.on_status(report, monotonic())

    contact = ContactMonitor(bump_ms2=args.contact_bump)
    hold = HeadingHold()

    def on_imu(message):
        a, g = message.linear_acceleration, message.angular_velocity
        now = monotonic()
        last = contact.last_t
        kind = contact.feed(now, (a.x, a.y, a.z), (g.x, g.y, g.z))
        if contact.rate is not None:
            s.setdefault('gyro', collections.deque(maxlen=600)).append((now, abs(contact.rate)))
        if last is not None:
            hold.feed(min(max(now - last, 0.), .1), contact.rate)
        trail = s.setdefault('hold_trail', collections.deque())
        if contact.command != 'forward':
            trail.clear()
        trail.append((now, hold.yaw))
        while trail and now - trail[0][0] > SWIPE_WINDOW_S:
            trail.popleft()
        side = 0.
        if (kind is None and contact.command == 'forward' and not contact.fired
                and not args.no_heading_hold and abs(hold.yaw) > SWIPE_DEG
                and abs(hold.yaw - trail[0][1]) >= SWIPE_FAST_DEG):
            kind = contact._fire('swipe')
            side = 1. if hold.yaw > 0 else -1.      # nose pushed left (ccw +): the thing is on the right
        if kind is None:
            return
        pose = s['pose'] or {}
        record('contact', kind=kind, command=contact.command, after_s=round(now - contact.since, 2),
               peak=dict((k, round(v, 2)) for k, v in contact.peak.items()), act=not args.no_contact,
               pose=[pose.get('x_m'), pose.get('y_m'), pose.get('yaw_deg')])
        if args.no_contact:
            return
        with policy_lock:
            stopped = policy.on_contact(kind, now)
        if stopped:
            s['contact_time'] = now
        if kind in ('bump', 'snag', 'swipe') and contact.command == 'forward' and 'x_m' in pose:
            s['contact_mark'] = (pose['x_m'], pose['y_m'], math.radians(pose['yaw_deg']), side)
            if args.execute:
                cmd_pub.publish(Twist())

    def on_pose(message):
        try:
            s['pose'] = json.loads(message.data)
            s['pose_time'] = monotonic()
            s['pose_hist'].append((s['pose_time'], s['pose']))
        except ValueError:
            return
        p = s['pose']
        if p.get('source') != 'marker' or p.get('since_marker_s') is None or 'x_m' not in p:
            return
        fix = (s['pose_time'] - p['since_marker_s'], p['x_m'], p['y_m'])
        last = s.get('last_fix')
        if last is not None and fix[0] - last[0] < .5:
            return
        s['last_fix'] = fix
        stuck = last and no_progress(last, fix, s['pulses'], policy.forward_speed)
        if stuck and not args.no_contact:
            record('no_progress', expected_m=stuck[0], moved_m=stuck[1], pose=[p['x_m'], p['y_m'], p.get('yaw_deg')])
            with policy_lock:
                backed = policy.on_no_progress(monotonic())
            if backed:
                if args.execute:
                    cmd_pub.publish(Twist())
                s['contact_mark'] = (p['x_m'], p['y_m'], math.radians(p.get('yaw_deg', 0.)), 0.)

    def on_laptop(message):
        if args.no_laptop:
            return
        try:
            result = offload_result(message.data, args)
        except (ValueError, KeyError, TypeError) as error:
            if s.get('laptop_error') != str(error):
                record('laptop_check_rejected', error=str(error))
            s['laptop_error'] = str(error)
            return
        with laptop_lock:
            s['laptop'].append(result)
        s['laptop_time'] = monotonic()

    def on_peer(message):
        try:
            s['peer'], s['peer_time'] = json.loads(message.data), monotonic()
        except ValueError:
            pass

    def publish_depth(disparity, stereo, stamp_msg):
        stamp = stamp_msg.header.stamp if hasattr(stamp_msg, 'header') else node.get_clock().now().to_msg()
        img, info, scan = depth_messages(disparity, s['geometry'], stereo.get('depth_xz'), stamp,
                                         Image, CameraInfo, LaserScan)
        depth_pub.publish(img)
        depth_info_pub.publish(info)
        scan_pub.publish(scan)
        jpg = CompressedImage()
        jpg.header, jpg.format, jpg.data = img.header, 'jpeg', depth_color_jpeg(cv2, disparity, s['geometry'])
        depth_color_pub.publish(jpg)

    def laptop_pick():
        """Fresh laptop result for a pair not checked yet, or None (then 'alive' says whether
        to wait for the next one or to check here)."""
        with laptop_lock:
            results = list(s['laptop'])
            frames = {side: list(v) for side, v in s['frame_log'].items()}
        last = s['last'][0] if s['last'] else None
        return pick_offload(results, frames, monotonic(), last)

    def laptop_alive():
        return not args.no_laptop and monotonic() - s['laptop_time'] < LAPTOP_ALIVE_S

    def set_check_source(source, **why):
        if s.get('check_source') != source:
            s['check_source'] = source
            record('check_source', source=source, **why)

    def run_check():
        """Corridor check on the newest synchronized pair not checked yet. While the laptop
        sends fresh results (/laptop/check) their image half is used; otherwise it runs here."""
        if {'left', 'right'} - set(s['frames']) or {'left', 'right'} - set(s['infos']):
            return
        if s['rectifier'] is None:
            size = s['infos']['left']['size']
            s['rectifier'] = Rectifier(cv2, s['infos'], size)
            s['geometry'] = so.stereo_geometry(s['infos']['left']['p'], s['infos']['right']['p'], np.eye(3).ravel())
            s['checker'] = so.StereoObstacle(s['geometry'], args.camera_height, args.camera_pitch,
                                             highpass_px=args.stereo_highpass)
        offset = s['geometry']['baseline'] / 2
        info = s['infos']['left']
        picked = laptop_pick() if laptop_alive() else None
        if picked is None and laptop_alive():
            return              # the next laptop result is on its way (~1/15 s)
        if picked is not None:
            image, (tl, ml, left), (tr, mr, right) = picked
            with laptop_lock:
                results = list(s['laptop'])
                frames = {side: list(v) for side, v in s['frame_log'].items()}
            s['skipped_views'] = skipped_offload(results, frames, s['last'][0] if s['last'] else None, tl)
            s['last'] = (tl, tr)
            set_check_source('laptop')
            t0 = monotonic()
            color_cache = []

            def color_frame():  # decoded only for waypoint photos
                if not color_cache:
                    color_cache.append(s['rectifier']('left', to_color(left)))
                return color_cache[0]
            # The pose as it was when these frames arrived, not now.
            pose_t, pose_now = s['pose_time'], s['pose']
            for t, p in reversed(list(s['pose_hist'])):
                if t <= min(ml, mr):
                    pose_t, pose_now = t, p
                    break
            taken = min(ml, mr)
        else:
            (tl, ml, left), (tr, mr, right) = s['frames']['left'], s['frames']['right']
            if abs(tl - tr) > .04 or s['last'] == (tl, tr):
                return
            s['last'] = (tl, tr)
            set_check_source('nano', laptop_off=bool(args.no_laptop),
                             laptop_silent_s=round(min(monotonic() - s['laptop_time'], 1e6), 1))
            t0 = monotonic()
            pose_t, pose_now = s.get('pose_time', -1e9), s['pose']
            taken = t0
            color = s['rectifier']('left', to_color(left))
            image, disparity = image_checks(cv2, s['checker'], s['geometry'], info, color,
                                            s['rectifier']('right', to_gray(right)), args)
            color_frame = lambda: color  # noqa: E731
            try:
                publish_depth(disparity, image['stereo'], left)
            except Exception as error:      # the topics are for viewing; never stop a check
                if s.get('depth_error') != str(error):
                    record('depth_publish_error', error=repr(error))
                s['depth_error'] = str(error)
        pose_age = taken - (pose_t if pose_t is not None else -1e9)
        if pose_now and pose_now.get('since_marker_s') is not None:
            pose_now = dict(pose_now, since_marker_s=pose_now['since_marker_s'] + pose_age)
        pose_now = map_pose(pose_now, s['pulses'], taken, policy.start if policy.start is not None else math.inf,
                            hint_pose)
        pose_now = after_contact(pose_now, taken, s.get('contact_time'))
        stereo = image['stereo']
        smear_dps, gyro_smear = gyro_smeared(list(s.get('gyro', ())), min(ml, mr))
        s['smear_dps'] = None if smear_dps is None else round(smear_dps, 1)
        if taken_while_turning(s['pulses'], min(ml, mr)) or gyro_smear:
            if gyro_smear:
                s['gyro_views'] = s.get('gyro_views', 0) + 1
            # Smeared by the turn: not judged (no points, walls or floor end). 2026-12-16 runs:
            # views taken mid-turn put partitions 1.5-2 m off on the route map 0.6-1 m ahead.
            s['turn_views'] = s.get('turn_views', 0) + 1
            stereo = dict(stereo, state='unknown', clearance_m=None, obstacle_xz=[], depth_xz=[],
                          turn_hint=None, smeared=True)
            image = dict(image, wall_pts=np.zeros((0, 2)), floor_end=None)
        s['depth_xz'] = stereo.get('depth_xz')
        s['free_line'] = None if stereo.get('smeared') else stereo.get('floor_line')
        if (not args.no_moving and not stereo.get('smeared') and pose_now and 'x_m' in pose_now
                and pose_now.get('std_m', 1.) <= MARK_MAX_STD_M
                and (s['pose'] or {}).get('std_m', 1.) <= MOVING_MAX_RAW_STD_M):
            # Moving objects (a person, another team's robot): tracked over the views, kept off
            # the route map; goal_advice waits while one is near the next metre of the route.
            cpose = centreline_pose((pose_now['x_m'], pose_now['y_m'], math.radians(pose_now['yaw_deg'])))
            tracker = s.setdefault('moving_tracker', MovingTracker())
            for t_k, r_k in s.pop('skipped_views', []):
                # Views skipped while the last check replanned: tracked only, at their own pose.
                p_k = None
                for t_p, p in reversed(list(s['pose_hist'])):
                    if t_p <= t_k:
                        p_k = p
                        break
                if (p_k is None or 'x_m' not in p_k or p_k.get('std_m', 1.) > min(MARK_MAX_STD_M, MOVING_MAX_RAW_STD_M)
                        or taken_while_turning(s['pulses'], t_k) or gyro_smeared(list(s.get('gyro', ())), t_k)[1]
                        or t_k <= tracker_last(tracker)):
                    continue
                cp_k = centreline_pose((p_k['x_m'], p_k['y_m'], math.radians(p_k['yaw_deg'])))
                tracker.update(t_k, cp_k, depth_off_walls(cp_k, list(r_k['stereo'].get('depth_xz') or []), s['walls']),
                               since=last_turn_end(s['pulses'], t_k))
                s['skipped_tracked'] = s.get('skipped_tracked', 0) + 1
            # Off the mapped walls: marker boards and partition feet changed shape between views
            # and were called moving (2026-12-21 replay: 6 of 13 calls).
            tracker.update(taken, cpose, depth_off_walls(cpose, [tuple(q) for q in (stereo.get('depth_xz') or [])],
                                                         s['walls']), since=last_turn_end(s['pulses'], taken))
            movers = tracker.moving_now(taken)
            suspects = [tr for tr in tracker.tracks
                        if tr['seen'] == taken and tr['confirm'] > 0 and not tr['moving'] and tr['id'] not in tracker.frozen]
            if suspects:
                # Seen moving once, not yet sure: not marked yet (a standing thing is marked a
                # view or two later; a walker never is).
                s['depth_xz'] = drop_moving([tuple(q) for q in s['depth_xz'] or []], cpose, suspects)
            if movers:
                s['depth_xz'] = drop_moving([tuple(q) for q in s['depth_xz'] or []], cpose, movers)
                stereo = dict(stereo, obstacle_xz=drop_moving([tuple(q) for q in stereo.get('obstacle_xz') or []],
                                                              cpose, movers))
                logged = s.setdefault('moving_logged', set())
                for tr in movers:
                    if tr['id'] not in logged:
                        logged.add(tr['id'])
                        record('moving_seen', id=tr['id'], x_m=round(tr['hist'][-1][1], 3),
                               y_m=round(tr['hist'][-1][2], 3), v=[round(v, 2) for v in tr['v']],
                               cells=tr['hist'][-1][3])
                        s['mark_frame'] = True     # keep the pair to check the call later
            s['moving'] = (taken, movers)
        if image.get('wall_error'):
            s['wall_error'] = image['wall_error']
        t_wall = monotonic()
        wall_pts = image['wall_pts']
        wall = wall_corridor(wall_pts, offset, args.check_distance)
        std_limit = pose_std_limit(pose_now, planner.goal if planner is not None else None, s['walls'])
        room = map_corridor(pose_now, s['walls'], args.check_distance, pose_age, std_limit)
        fe = image.get('floor_end')
        if stereo['state'] != 'clear' and not args.no_floor_end:
            ahead = room.get('clearance_m') if room.get('clearance_m') is not None else MAP_MAX_RANGE_M
            if fe and fe['end_m'] <= args.check_distance + MARK_BEYOND_M and \
                    fe['end_m'] > args.check_distance + FLOOR_END_BLOCK_EXTRA_M and \
                    fe['end_m'] < ahead - FLOOR_END_MAP_MARGIN_M:
                # Beyond the check distance: on the route map (depth marks), not a block.
                s['depth_xz'] = sorted(set(s.get('depth_xz') or []) | set(fe['marks']))
            elif fe and fe['end_m'] <= args.check_distance + FLOOR_END_BLOCK_EXTRA_M and \
                    fe['end_m'] < ahead - FLOOR_END_MAP_MARGIN_M:
                stereo = dict(stereo, state='blocked', clearance_m=fe['end_m'], floor_end=fe['end_m'],
                              obstacle_xz=sorted(set(stereo.get('obstacle_xz') or []) | set(fe['marks'])))
                if wall['state'] == 'clear':
                    wall = dict(wall, state='unknown')   # a seen floor line beyond does not clear it
        result = combine(stereo, wall, room)
        if planner is not None:
            seen = stereo.get('obstacle_xz') if result['source'] == 'stereo' else None
            if result['source'] == 'wall' and result['state'] == 'blocked':
                # A floor line close ahead that the map does not have: a box's foot (06:57:21).
                ahead = room.get('clearance_m') if room.get('clearance_m') is not None else MAP_MAX_RANGE_M
                if wall['clearance_m'] is not None and wall['clearance_m'] < ahead - FLOOR_END_MAP_MARGIN_M:
                    seen = wall_marks(wall_pts, offset, args.check_distance) or None
            result['goal'] = goal_advice(pose_now, pose_age, result['state'],
                                         result['state'] == 'blocked' and result['source'] in ('stereo', 'wall'),
                                         seen)
            result = path_forward(result, result['goal'], args.forward_pulse * policy.forward_speed)
            if (result['goal'] and result['goal'][0] == 'forward' and result['state'] == 'blocked'
                    and result.get('source') == 'map' and pose_now and 'x_m' in pose_now):
                map_blocked_route(pose_now)
            if patrol['snapshot']:
                # Photo at the waypoint: the hook for later checks (fire, extinguisher).
                photo_dir.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(photo_dir / (patrol['snapshot'] + '.jpg')), color_frame())
                record('waypoint_photo', file=str(photo_dir / (patrol['snapshot'] + '.jpg')), pose=pose_now)
                patrol['snapshot'] = None
            route = (getattr(planner, 'last_route', None) or (([], 0.), None))[0][0]
            avoid_pub.publish(String(data=json.dumps(dict(
                marks=planner.marks_xy(), route=[[round(float(a), 3), round(float(b), 3)] for a, b in route[::3]]))))
            status_pub_patrol.publish(String(data=json.dumps(dict(
                goal=list(goals[patrol['index']]), index=patrol['index'], lap=patrol['laps'],
                advice=list(result['goal'])))))
        if (result['state'] == 'clear' and stereo.get('clearance_m') is None and pose_now and 'x_m' in pose_now
                and caution_ahead(axle_pose((pose_now['x_m'], pose_now['y_m'], math.radians(pose_now['yaw_deg']))),
                                  list(s.get('recent_marks', ())), monotonic())):
            result['caution'] = True
            if monotonic() - s.get('caution_logged', -math.inf) > 2.:
                s['caution_logged'] = monotonic()
                record('caution', source=result.get('source'), stereo=stereo.get('state'),
                       pose=[pose_now['x_m'], pose_now['y_m'], pose_now['yaw_deg']])
        if pose_now and 'x_m' in pose_now:
            result['pose_used'] = {k: pose_now.get(k) for k in ('x_m', 'y_m', 'yaw_deg', 'std_m', 'source', 'hint_travel_m')}
        result['ms'] = dict(image.get('ms') or {}, rest=round((monotonic() - t_wall) * 1000))
        result['image_from'] = s['check_source']
        if picked is not None:
            result['ms']['age'] = round((monotonic() - taken) * 1000)
        # Laptop results: the frames' age when used (transfer + laptop check + this half).
        s['check_ms'].append((monotonic() - taken) * 1000)
        # Status messages queue up while a check runs; allow for that time.
        policy.status_timeout = 1. + 1.5 * s['check_ms'][-1] / 1000
        # A check finishes ~0.6 s after its frames arrived on the Nano; with a fixed 0.5 s age
        # limit no view was ever fresh and the 2026-12-09 14:25 run stood still for 50 s.
        policy.max_check_age = .5 + 1.5 * s['check_ms'][-1] / 1000
        policy.continuous_max_age = min(CONTINUOUS_MAX_AGE_CAP_S,
                                        max(CONTINUOUS_MAX_AGE_S, .3 + 1.2 * s['check_ms'][-1] / 1000))
        del s['check_ms'][:-50]
        # Capture time on this clock: arrival of the later frame of the pair.
        with policy_lock:
            policy.on_check(result, min(ml, mr))
        s['result'] = result
        moving = args.continuous and policy.command == 'forward'
        marked = s.pop('mark_frame', False) and s['mark_saved'] < MAX_MARK_FRAMES
        if marked or monotonic() - s.get('saved_time', -math.inf) >= .5 and (
                (result['state'] == 'blocked' and s['blocked_saved'] < MAX_BLOCKED_FRAMES)
                or (moving and result['state'] != 'clear' and s['moving_saved'] < MAX_MOVING_FRAMES)):
            s['saved_time'] = monotonic()   # at most 2 pairs a second (laptop checks come ~15/s)
            # Keep the pair so a blocked view can be checked later (scripts/annotate_check.py);
            # the 2026-12-10 patrol stopped on 'blocked' views nobody could look at. With
            # --continuous also non-clear views taken while driving forward (17:01 m22 run:
            # every one was stereo 'unknown', cause not yet known).
            kind = 'mark' if marked else 'moving' if moving else 'blocked'
            s[kind + '_saved'] += 1
            name = '%s-%s' % (kind, datetime.now().strftime('%H%M%S-%f')[:10])
            photo_dir.mkdir(parents=True, exist_ok=True)
            for side, raw in (('left', left), ('right', right)):
                path = photo_dir / ('%s-%s.jpg' % (name, side))
                if isinstance(raw, CompressedImage):
                    path.write_bytes(bytes(raw.data))
                else:
                    cv2.imwrite(str(path), to_color(raw))
            record(kind + '_frames', file=str(photo_dir / name),
                   source=result.get('source'), state=result['state'], stereo=result.get('stereo_state'),
                   clearance_m=result.get('clearance_m'), pose=pose_now, smear_dps=s.get('smear_dps'))

    def call_enable(value):
        nonlocal enabled
        if not enable.wait_for_service(timeout_sec=3):
            raise RuntimeError('no /jetbot/enable service')
        if value:
            enabled = True      # 답이 늦거나 기다리는 중에 정지해도 모터가 켜졌을 수 있으므로 끝낼 때 끈다
        future = enable.call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not (future.done() and future.result().success):
            raise RuntimeError('enable failed' if value else 'disable failed')

    for side in ('left', 'right'):
        node.create_subscription(CameraInfo, '/stereo/%s/camera_info' % side,
                                 lambda m, side=side: on_info(side, m), qos_profile_sensor_data)
        if args.raw:
            node.create_subscription(Image, '/stereo/%s/image_raw' % side,
                                     lambda m, side=side: on_image(side, m), qos_profile_sensor_data)
        else:
            node.create_subscription(CompressedImage, '/stereo/%s/image_raw/compressed' % side,
                                     lambda m, side=side: on_image(side, m), qos_profile_sensor_data)
    node.create_subscription(String, '/jetbot/status', on_status, 10)
    node.create_subscription(String, '/nano/pose_json', on_pose, 10)
    node.create_subscription(String, '/nano/peer_json', on_peer, 10)
    node.create_subscription(String, LAPTOP_TOPIC, on_laptop, 5)
    node.create_subscription(Imu, '/nano/imu', on_imu, qos_profile_sensor_data)

    record('start', execute=args.execute, duration_s=args.duration, check_distance_m=args.check_distance)
    reason, last_report = 'not_started', 0.
    enabled = False
    worker_stop = threading.Event()
    try:
        end = monotonic() + 8
        while monotonic() < end and (policy.status is None or len(s['frames']) < 2):
            rclpy.spin_once(node, timeout_sec=.05)
        if policy.status is None:
            raise RuntimeError('no /jetbot/status')
        if not args.skip_stereo_check:
            offsets = []
            end = monotonic() + 6
            while monotonic() < end and len(offsets) < 3:
                rclpy.spin_once(node, timeout_sec=.05)
                if {'left', 'right'} - set(s['frames']) or {'left', 'right'} - set(s['infos']):
                    continue
                (tl, _, left), (tr, _, right) = s['frames']['left'], s['frames']['right']
                if abs(tl - tr) > .04 or s.get('aligned_pair') == (tl, tr):
                    continue
                s['aligned_pair'] = (tl, tr)
                rect = Rectifier(cv2, s['infos'], s['infos']['left']['size'])
                offset, n = stereo_row_offset(cv2, rect('left', to_gray(left)), rect('right', to_gray(right)))
                if offset is not None:
                    offsets.append(offset)
            row = float(np.median(offsets)) if offsets else None
            record('stereo_alignment', row_offset_px=row, samples=len(offsets))
            if row is not None and abs(row) > STEREO_MAX_ROW_OFFSET_PX:
                print('STEREO MISALIGNED: rows %.0f px apart (limit %.0f)' % (row, STEREO_MAX_ROW_OFFSET_PX), flush=True)
            if args.execute and row is not None and abs(row) > STEREO_MAX_ROW_OFFSET_PX:
                raise RuntimeError('stereo cameras misaligned: rows %.0f px apart (limit %.0f); '
                                   'stereo cannot see obstacles. Fix the camera mount / recalibrate, '
                                   'or pass --skip-stereo-check' % (row, STEREO_MAX_ROW_OFFSET_PX))
        if args.execute:
            if policy.status.get('enabled'):
                raise RuntimeError('motors already enabled by something else')
            call_enable(True)
        policy.begin(monotonic())

        def check_failed(error):
            """Stop, log, go on with the next view; end the run only on CHECK_ERROR_MAX in a row."""
            import traceback
            now = monotonic()
            errors = s.setdefault('check_errors', [])
            errors[:] = [t for t in errors if now - t <= CHECK_ERROR_WINDOW_S] + [now]
            record('check_error', error=repr(error), where=traceback.format_exc(limit=-3)[-600:],
                   count=len(errors), resume=len(errors) < CHECK_ERROR_MAX)
            with policy_lock:
                if len(errors) >= CHECK_ERROR_MAX:
                    policy._end('check_error')
                else:
                    policy.on_check_error(now)
            if args.execute:
                cmd_pub.publish(Twist())

        if args.continuous:
            def check_worker():
                # OpenCV releases the GIL: the main loop keeps spinning and refreshing /cmd_vel.
                while not worker_stop.is_set() and not policy.ended:
                    before = s['last']
                    try:
                        run_check()
                    except Exception as error:      # never leave the robot driving on a dead check
                        check_failed(error)
                    if s['last'] == before:
                        worker_stop.wait(.01)
            s['worker'] = threading.Thread(target=check_worker, daemon=True)
            s['worker'].start()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.01)
            # spin_once runs one callback; after a long check images, status and pose have
            # queued up, and one per loop let /jetbot/status go stale (2026-12-09 17:26
            # goal runs ended status_stale). Drain what is waiting.
            for _ in range(5 if args.continuous else 20):
                rclpy.spin_once(node, timeout_sec=0.)
            if policy.command == 'stop' and not args.continuous:
                # Not during a pulse: a check blocks ~0.3-0.6 s, longer than the driver's
                # 0.3 s command timeout, so /cmd_vel must keep flowing while moving.
                try:
                    run_check()
                except Exception as error:
                    check_failed(error)
                # A check can take 2-3 s when the view is cluttered (the TurtleBot, 17:26-17:29
                # runs ended status_stale / camera_stale). Take in what arrived meanwhile so
                # the stale checks judge the sources, not the check's length.
                for _ in range(40):
                    rclpy.spin_once(node, timeout_sec=0.)
            with policy_lock:
                command, reason = policy.step(monotonic())
            def pulse_record():
                extra = dict(hold_ticks=hold.ticks, hold_peak_deg=round(hold.peak, 1),
                             hold_end_deg=round(hold.yaw, 1)) if contact.command == 'forward' else {}
                record('pulse_imu', command=contact.command, s=round(monotonic() - contact.since, 2),
                       **dict(dict((k, round(v, 2)) for k, v in contact.peak.items()), **extra))
            if command != 'stop' and reason not in ('pulse', 'continued'):
                if contact.command != 'stop':
                    pulse_record()
                contact.start(command, monotonic())
                hold.start()
            elif command == 'stop' and contact.command != 'stop':
                pulse_record()
                contact.start('stop', monotonic())
            if command != 'stop' and reason not in ('pulse', 'continued'):
                s['pulses'].append((monotonic(), command, max(0., policy.until - monotonic())))
                del s['pulses'][:-200]
            elif reason == 'continued' and s['pulses']:
                start, kind, _ = s['pulses'][-1]       # the forward pulse just got longer
                s['pulses'][-1] = (start, kind, max(0., policy.until - start))
            if args.execute:
                twist = Twist()
                sent = command if args.no_heading_hold else hold.command(command, monotonic())
                if sent != command:
                    contact.hold_turn_t = monotonic()
                twist.linear.x, twist.angular.z = twist_values(sent)
                cmd_pub.publish(twist)
            if (command, reason) != s['decision'] and reason not in ('pulse', 'waiting_for_view'):
                result = s.get('result') or {}
                record('decision', command=command, reason=reason, corridor=result.get('state'), source=result.get('source'),
                       wall=result.get('wall'), stereo=result.get('stereo_state'), map=result.get('map'),
                       clearance_m=result.get('clearance_m'), turn_hint=result.get('turn_hint'), goal=result.get('goal'), ms=result.get('ms'),
                       floating_blobs=result.get('floating_blobs'), path_forward_m=result.get('path_forward_m'),
                       pose=s['pose'], pose_used=result.get('pose_used'), smear_dps=s.get('smear_dps'),
                       battery_v=(policy.status or {}).get('battery_voltage'))
            if reason == 'short_room' and (command, reason) != s['decision']:
                pu = (s.get('result') or {}).get('pose_used') or {}
                if pu.get('x_m') is not None and pu.get('yaw_deg') is not None:
                    t_sr = monotonic()
                    rooms = s.setdefault('short_rooms', [])
                    rooms[:] = [q for q in rooms if t_sr - q[0] <= SHORT_ROOM_WINDOW_S
                                and math.hypot(q[1] - pu['x_m'], q[2] - pu['y_m']) <= SHORT_ROOM_NEAR_M]
                    rooms.append((t_sr, pu['x_m'], pu['y_m']))
                    if len(rooms) >= SHORT_ROOM_REPEATS:
                        rooms.clear()
                        s['room_mark'] = (pu['x_m'], pu['y_m'], math.radians(pu['yaw_deg']))
                        record('short_room_repeat', times=SHORT_ROOM_REPEATS,
                               pose=[pu['x_m'], pu['y_m'], pu['yaw_deg']])
            s['decision'] = (command, reason)
            now = monotonic()
            if now - last_report >= .5:
                last_report = now
                ms = s['check_ms']
                status_pub.publish(String(data=json.dumps(dict(
                    execute=args.execute, command=command, reason=reason, counts=policy.counts,
                    corridor=(s.get('result') or {}).get('state'), pose=s['pose'],
                    check_ms=round(float(np.median(ms))) if ms else None,
                    elapsed_s=round(now - policy.start, 1)))))
            if policy.ended:
                break
            if args.continuous:
                # Give the check thread the GIL: a busy main loop made checks 2.4 s instead
                # of 1.0 s (2026-12-10 16:05 dry run). /cmd_vel still goes out every ~50 ms.
                sleep(.04)
    except KeyboardInterrupt:
        reason = 'interrupted'
    except Exception as error:
        reason = 'error %s' % error
    finally:
        worker_stop.set()
        if s.get('worker') is not None:
            s['worker'].join(timeout=5)     # a check still running would write to the closed log
        try:
            cmd_pub.publish(Twist())
            if enabled:
                call_enable(False)
        except Exception as error:     # context already shut down by a signal
            reason += ' (stop: %s)' % error
        ms = s['check_ms']
        record('stop', reason=reason, counts=policy.counts, turn_views_skipped=s.get('turn_views', 0), gyro_views_skipped=s.get('gyro_views', 0),
               skipped_views_tracked=s.get('skipped_tracked', 0),
               check_ms_median=round(float(np.median(ms))) if ms else None)
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
