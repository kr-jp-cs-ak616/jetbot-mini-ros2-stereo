#!/usr/bin/env python3
"""Front obstacle check from the rectified stereo pair, independent of the map.

The robot may drive forward only when the camera positively sees free floor in
its own corridor out to the requested distance and sees nothing standing up in
that corridor closer than it. Textureless views (a plain white partition up
close) give no depth, so they count as "unknown", never as "free".

Run directly to print the live result without moving the robot:
    python3 scripts/stereo_obstacle.py
"""

import math
from pathlib import Path

import numpy as np

SCALE = .5                 # match on half-resolution images (faster, enough for 0.35-2 m)
NUM_DISPARITIES = 144      # at half resolution: nearest measurable depth ~0.33 m
MIN_ROW_GRADIENT_ENERGY = 100.   # mean d/dx^2 over 7x7 (half-size image): less = horizontal edge only
CORRIDOR_HALF_WIDTH_M = .09    # JetBot Mini is ~13 cm wide; keep ~2.5 cm margin a side
OBSTACLE_MIN_HEIGHT_M = .03    # anything taller than 3 cm above the floor blocks the path
OBSTACLE_MAX_HEIGHT_M = .30    # ignore things above the robot (table edges, lamps)
FLOOR_TOLERANCE_M = .02
MIN_OBSTACLE_POINTS = 25
MIN_FLOOR_FRACTION = .25   # share of the floor strip that must be confirmed floor
NEAREST_FLOOR_M = .40      # the camera cannot see the floor closer than ~0.37 m
DEFAULT_PITCH_DEG = 1.0    # final mount + recal 2026-12-11: wall-foot line at a tape-measured 0.65 m; same in start_reference_localization.sh
FLOOR_FIT_MIN_POINTS = 200
LR_MAX_DIFF_PX = 1.        # left-right consistency: left and right disparity agree within this
GROUND_TOLERANCE_M = .06   # an obstacle blob's lowest pixel must come this close to the floor
# Floor plane fit limits: |a| (slope along z, pitch), |b| (slope along x, roll), |c - camera height| m.
# The fit may move this far from the mounting values. FIXED_FLOOR_LIMITS keeps it near the mount
# (+-6 deg pitch, +-4 deg roll, +-2 cm); the wide default let a glossy floor's reflections pull it.
FLOOR_PLANE_LIMITS = (.2, .2, .04)
FIXED_FLOOR_LIMITS = (math.tan(math.radians(6)), math.tan(math.radians(4)), .02)
HIGHPASS_SIGMA_PX = 0.     # >0: match on image minus its Gaussian blur of this sigma (full-size px), 0 = off
# Something nearer than the matcher reaches (~0.33 m) filling the view: no 'clear' then (near_fill).
# With HIGHPASS on, trousers right in front matched as floor and a box face beside the floor read
# 'clear' (2026-12-23 15:20, 15:22:49); without it those views were 'blocked' only by noise at the limit.
NEAR_GUARD = False
NEAR_SCALE = .25           # a second, coarse match: at quarter size the search reaches ~0.2 m
NEAR_DISPARITIES = 80
NEAR_M = .42               # standing points nearer than this, within NEAR_HALF_M of the centreline,
NEAR_HALF_M = .12
NEAR_BLOB_PX = 300         # ... in one blob this big (quarter-size px): 'near_blob'
PLAIN_STEP = 10.           # corridor columns with no colour step above this (Lab, a/b x2) from the
PLAIN_SHARE = .40          # 0.40 m floor up to the horizon, this share of them: 'plain_face'


def stereo_geometry(p_left, p_right, r_left):
    """Rectified intrinsics, baseline and rectified->left-camera rotation from CameraInfo P/R."""
    pl = np.asarray(p_left, dtype=float).reshape(3, 4)
    pr = np.asarray(p_right, dtype=float).reshape(3, 4)
    baseline = -pr[0, 3] / pr[0, 0] + pl[0, 3] / pl[0, 0]
    if not (pl[0, 0] > 0 and pl[1, 1] > 0 and baseline > 0):
        raise ValueError('camera_info has no usable rectified stereo projection')
    return dict(fx=pl[0, 0], fy=pl[1, 1], cx=pl[0, 2], cy=pl[1, 2], baseline=baseline,
                rotation=np.asarray(r_left, dtype=float).reshape(3, 3))


def points_from_disparity(disparity, geometry, scale=SCALE):
    """Return (lateral, height-below-lens, depth) per valid pixel in the left camera frame.

    x is to the right, y is down, z is forward; the rectification rotation is undone
    so the frame is the physical left camera (mounted level, camera_pitch_deg 0).
    """
    g = geometry
    fx, fy, cx, cy = g['fx'] * scale, g['fy'] * scale, g['cx'] * scale, g['cy'] * scale
    disparity = np.asarray(disparity, dtype=float)
    rows, cols = np.indices(disparity.shape)
    valid = np.isfinite(disparity) & (disparity > .5)
    d = disparity[valid]
    z = fx * g['baseline'] / d
    xyz = np.column_stack(((cols[valid] - cx) * z / fx, (rows[valid] - cy) * z / fy, z))
    return xyz @ g['rotation'], rows[valid], cols[valid]


def level_points(points, pitch_deg):
    """Rotate camera-frame points (x right, y down, z forward) into a level frame
    for a camera tilted down by pitch_deg."""
    xyz = np.asarray(points, dtype=float).reshape(-1, 3)
    c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    return np.column_stack((xyz[:, 0], xyz[:, 1] * c + xyz[:, 2] * s, -xyz[:, 1] * s + xyz[:, 2] * c))


def floor_heights(points, camera_height_m, iterations=80):
    """Height of each level-frame point above the floor.

    The floor plane y = a*z + b*x + c is fitted from the data with RANSAC, so a
    few degrees of unknown pitch or roll do not turn the floor into an obstacle
    and the foot of a wall does not drag the fit. Falls back to the flat floor at
    camera_height_m when too little floor is visible. Returns (heights, fitted).
    """
    plane = floor_plane(points, camera_height_m, iterations)
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    if plane is None:
        return camera_height_m - y, False
    a, b, c = plane
    return a * z + b * x + c - y, True


def floor_plane(points, camera_height_m, iterations=80, limits=None):
    """(a, b, c) of the floor y = a*z + b*x + c fitted to level-frame points, or None."""
    la, lb, lc = limits or FLOOR_PLANE_LIMITS
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    flat = camera_height_m - y
    near = np.flatnonzero((np.abs(flat) < .06) & (z > .3) & (z < 1.6) & (np.abs(x) < .6))
    if near.size < FLOOR_FIT_MIN_POINTS:
        return None
    rng = np.random.default_rng(0)
    sample = near if near.size <= 4000 else rng.choice(near, 4000, replace=False)
    design = np.column_stack((z[sample], x[sample], np.ones(sample.size)))
    target = y[sample]
    best, best_count = None, 0
    for _ in range(iterations):
        pick = rng.choice(sample.size, 3, replace=False)
        try:
            a, b, c = np.linalg.solve(design[pick], target[pick])
        except np.linalg.LinAlgError:
            continue
        if abs(a) > la or abs(b) > lb or abs(c - camera_height_m) > lc:
            continue
        count = int((np.abs(design @ (a, b, c) - target) < .012).sum())
        if count > best_count:
            best, best_count = (a, b, c), count
    if best is None or best_count < FLOOR_FIT_MIN_POINTS * sample.size / near.size:
        return None
    inliers = np.abs(design @ best - target) < .012
    a, b, c = np.linalg.lstsq(design[inliers], target[inliers], rcond=None)[0]
    if abs(a) > la or abs(b) > lb or abs(c - camera_height_m) > lc:
        return None
    return float(a), float(b), float(c)


SMOOTH_WINDOW = 9          # px (half-size image) for smooth_disparity
SMOOTH_MIN_VALID = .8      # share of the window with a (left-right consistent) match
SMOOTH_MAX_STD_PX = 1.     # disparity std over the window


def smooth_disparity(disparity):
    """Pixels whose surrounding matches are dense and even (a plain face filled between edges)."""
    import cv2
    d = np.asarray(disparity, np.float32)
    valid = np.isfinite(d) & (d > 0)
    v = np.where(valid, d, 0.).astype(np.float32)
    k = (SMOOTH_WINDOW, SMOOTH_WINDOW)
    n = cv2.boxFilter(valid.astype(np.float32), -1, k, normalize=False)
    s1 = cv2.boxFilter(v, -1, k, normalize=False)
    s2 = cv2.boxFilter(v * v, -1, k, normalize=False)
    mean = s1 / np.maximum(n, 1.)
    std = np.sqrt(np.maximum(s2 / np.maximum(n, 1.) - mean ** 2, 0.))
    return valid & (n >= SMOOTH_MIN_VALID * SMOOTH_WINDOW ** 2) & (std < SMOOTH_MAX_STD_PX)


def ground_connected(disparity, geometry, camera_height_m, pitch_deg=DEFAULT_PITCH_DEG, scale=SCALE,
                     tolerance_m=GROUND_TOLERANCE_M, info=None):
    """Disparity with obstacle blobs that do not stand on the floor removed (set to NaN).

    Standing pixels (OBSTACLE_MIN_HEIGHT_M..OBSTACLE_MAX_HEIGHT_M above the floor) are
    grouped into connected blobs in the image. A real object stands on the floor, so at the
    blob's depth (median disparity) its lowest pixel row must reach the floor line: the point
    at that row is at most tolerance_m above the floor. A false match floating in the image
    does not: on 2026-12-10 a fire extinguisher ~2 m away matched as 0.48 m, 12 cm up, with
    the floor line for 0.48 m some 200 px lower. info, if a list, gets one dict per blob.
    """
    import cv2
    disparity = np.asarray(disparity, dtype=np.float32)
    xyz, rows, cols = points_from_disparity(disparity, geometry, scale)
    if not len(xyz):
        return disparity
    level = level_points(xyz, pitch_deg)
    plane = floor_plane(level, camera_height_m)
    a, b, c = plane if plane is not None else (0., 0., camera_height_m)
    height = a * level[:, 2] + b * level[:, 0] + c - level[:, 1]
    standing = (height >= OBSTACLE_MIN_HEIGHT_M) & (height <= OBSTACLE_MAX_HEIGHT_M)
    mask = np.zeros(disparity.shape, np.uint8)
    mask[rows[standing], cols[standing]] = 1
    count, labels = cv2.connectedComponents(mask, connectivity=8)
    g = geometry
    fx, fy, cx, cy = g['fx'] * scale, g['fy'] * scale, g['cx'] * scale, g['cy'] * scale
    cosp, sinp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    out = disparity.copy()
    for label in range(1, count):
        r, q = np.nonzero(labels == label)
        d = float(np.median(disparity[r, q]))
        z = fx * g['baseline'] / d
        bottom = r.max()
        u = float(q[r == bottom].mean())
        cam = np.array([(u - cx) * z / fx, (bottom - cy) * z / fy, z]) @ g['rotation']
        lx, ly, lz = cam[0], cam[1] * cosp + cam[2] * sinp, -cam[1] * sinp + cam[2] * cosp
        lowest = a * lz + b * lx + c - ly
        grounded = lowest <= tolerance_m
        if info is not None:
            # floor line row for this depth, for logs and the annotated view
            floor_y = a * lz + b * lx + c
            floor_cam = np.array([lx, floor_y * cosp - lz * sinp, floor_y * sinp + lz * cosp]) @ g['rotation'].T
            info.append(dict(pixels=int(r.size), depth_m=round(z, 2), bottom_row=int(bottom),
                             floor_row=int(round(fy * floor_cam[1] / floor_cam[2] + cy)),
                             lowest_m=round(float(lowest), 3), grounded=bool(grounded),
                             col=int(round(u))))
        if not grounded:
            out[r, q] = np.nan
    return out


def near_fill(color, gray_right, geometry, camera_height_m, pitch_deg=DEFAULT_PITCH_DEG):
    """'near_blob' / 'plain_face' when something nearer than the stereo range fills the corridor, else None.

    color: rectified left BGR, gray_right: rectified right grey (full size).
      near_blob   a coarse quarter-size match (high-passed, left-right checked) finds one blob of
                  standing points nearer than NEAR_M in the corridor (trousers 1600-4700 px on
                  2026-12-23; open floor and far objects at most 390 in 1057 pairs)
      plain_face  most corridor columns are one plain colour from the 0.40 m floor up to the
                  horizon: no floor/wall foot in between (a box face 0.51; others at most 0.32)
    """
    import cv2
    g = geometry
    sc = NEAR_SCALE
    gray_left = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    q = [cv2.resize(im, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA).astype(np.float32)
         for im in (gray_left, gray_right)]
    q = [np.clip(im - cv2.GaussianBlur(im, (0, 0), 5) + 128, 0, 255).astype(np.uint8) for im in q]
    h, w = q[0].shape
    nd = NEAR_DISPARITIES
    matcher = cv2.StereoSGBM_create(minDisparity=0, numDisparities=nd, blockSize=5, P1=8 * 25, P2=32 * 25,
                                    disp12MaxDiff=1, uniquenessRatio=12, speckleWindowSize=30, speckleRange=2,
                                    mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    pad = [cv2.copyMakeBorder(im, 0, 0, nd, 0, cv2.BORDER_REPLICATE) for im in q]
    left = matcher.compute(*pad)[:, nd:].astype(np.float32) / 16
    mirrored = [cv2.copyMakeBorder(cv2.flip(im, 1), 0, 0, nd, 0, cv2.BORDER_REPLICATE) for im in (q[1], q[0])]
    right = cv2.flip(matcher.compute(*mirrored)[:, nd:], 1).astype(np.float32) / 16
    rows, cols = np.indices((h, w))
    target = np.rint(cols - left).astype(int)
    ok = (left > .5) & (target >= 0) & (target < w)
    good = np.zeros((h, w), bool)
    good[ok] = np.abs(right[rows[ok], target[ok]] - left[ok]) <= 1
    fx, fy, cx, cy = g['fx'] * sc, g['fy'] * sc, g['cx'] * sc, g['cy'] * sc
    with np.errstate(divide='ignore', invalid='ignore'):
        z = np.where(good, fx * g['baseline'] / left, np.nan)
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    y = (rows - cy) / fy * z
    lz, ly = -y * sp + z * cp, y * cp + z * sp
    lateral = (cols - cx) / fx * z - g['baseline'] / 2
    near = (np.isfinite(z) & (lz < NEAR_M) & (lz > .15) & (camera_height_m - ly > OBSTACLE_MIN_HEIGHT_M)
            & (np.abs(lateral) <= NEAR_HALF_M))
    count, _, stats, _ = cv2.connectedComponentsWithStats(near.astype(np.uint8), connectivity=8)
    if count > 1 and stats[1:, cv2.CC_STAT_AREA].max() >= NEAR_BLOB_PX:
        return 'near_blob'

    def pixel(x, z_m):
        d = camera_height_m * sp + z_m * cp
        return fx * x / d + cx, fy * (camera_height_m * cp - z_m * sp) / d + cy
    off = g['baseline'] / 2
    u0, u1 = int(pixel(off - CORRIDOR_HALF_WIDTH_M, .45)[0]), int(pixel(off + CORRIDOR_HALF_WIDTH_M, .45)[0])
    bottom, top = min(h - 1, int(pixel(0., .40)[1])), int(pixel(0., 4.)[1]) - 6
    small = cv2.resize(color, (w, h), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    lab[:, :, 1:] *= 2.
    seg = lab[max(0, top):bottom + 1, max(0, u0):min(w, u1 + 1)]
    if seg.shape[0] > 4 and seg.shape[1]:
        step = np.abs(seg[3:] - seg[:-3]).max(axis=2).max(axis=0)
        if (step < PLAIN_STEP).mean() >= PLAIN_SHARE:
            return 'plain_face'
    return None


def guard_clear(stereo, color, gray_right, geometry, camera_height_m, pitch_deg=DEFAULT_PITCH_DEG):
    """With NEAR_GUARD, a 'clear' stereo result becomes 'unknown' when near_fill() finds something."""
    if NEAR_GUARD and stereo.get('state') == 'clear':
        reason = near_fill(color, gray_right, geometry, camera_height_m, pitch_deg)
        if reason:
            stereo.update(state='unknown', clearance_m=None, near_fill=reason)
    return stereo


def corridor_clearance(points, camera_height_m, lens_offset_m, check_distance_m,
                       pitch_deg=DEFAULT_PITCH_DEG):
    """Classify the robot corridor ahead.

    Returns dict(clearance_m, state, obstacle_points, floor_fraction):
      state 'blocked'  - something stands in the corridor; clearance_m is its distance
      state 'clear'    - floor seen free out to check_distance_m and nothing in the way
      state 'unknown'  - not enough depth to tell (treat as blocked for driving)
    lens_offset_m is how far the robot centre line is to the right of the left lens.
    """
    xyz = level_points(points, pitch_deg)
    lateral = xyz[:, 0] - lens_offset_m
    height, fitted = floor_heights(xyz, camera_height_m)
    depth = xyz[:, 2]
    inside = (np.abs(lateral) <= CORRIDOR_HALF_WIDTH_M) & (depth > .05)
    standing = inside & (height >= OBSTACLE_MIN_HEIGHT_M) & (height <= OBSTACLE_MAX_HEIGHT_M)
    if standing.sum() >= MIN_OBSTACLE_POINTS:
        near = np.sort(depth[standing])
        # distance of the nearest solid cluster, robust to a few stray matches
        clearance = float(near[MIN_OBSTACLE_POINTS - 1])
    else:
        clearance = math.inf
    obstacle_points = int((standing & (depth < max(check_distance_m, clearance + .01))).sum())
    if clearance <= check_distance_m:
        return dict(clearance_m=clearance, state='blocked', obstacle_points=obstacle_points,
                    floor_fraction=None, floor_fitted=fitted)
    # Positive evidence of free floor: confirmed floor points spread over the strip
    # from the nearest visible floor out to the check distance.
    floor = inside & (np.abs(height) <= FLOOR_TOLERANCE_M)
    floor_depth = depth[floor & (depth >= NEAREST_FLOOR_M) & (depth <= check_distance_m)]
    bins = np.arange(NEAREST_FLOOR_M, check_distance_m + 1e-9, .04)
    if len(bins) < 2:
        bins = np.array([NEAREST_FLOOR_M, check_distance_m])
    filled = np.histogram(floor_depth, bins=bins)[0] >= 3
    fraction = float(filled.mean())
    # The last bin matters most: free floor right at the check distance.
    if fraction >= MIN_FLOOR_FRACTION and filled[-1]:
        return dict(clearance_m=None if math.isinf(clearance) else clearance, state='clear',
                    obstacle_points=obstacle_points, floor_fraction=round(fraction, 2),
                    floor_fitted=fitted)
    return dict(clearance_m=None, state='unknown', obstacle_points=obstacle_points,
                floor_fraction=round(fraction, 2), floor_fitted=fitted)


def newest_pair(lefts, rights, tolerance_s=.04):
    """Newest (left, right) frames captured within tolerance (15 fps: same capture <40 ms)."""
    best = None
    for left in lefts:
        for right in rights:
            if abs(left[0] - right[0]) <= tolerance_s and (best is None or min(left[0], right[0]) > best[0]):
                best = (min(left[0], right[0]), left, right)
    return None if best is None else (best[1], best[2])


GPU_STEREO_ADDR = ('127.0.0.1', 7712)    # docker/gpu_stereo/gpu_stereo_server.py on the Nano host


class GpuMatcher:
    """StereoSGBM-like compute() from the Nano GPU server; falls back to the CPU matcher.

    The server (VPI 1.2 CUDA SGM, ~50 ms a pair vs ~370 ms for SGBM on the CPU) runs on the
    Nano host because the ROS container has no GPU. On any error this pair and the next
    RETRY_S use the CPU, so a stopped server only costs speed.
    """
    RETRY_S = 10.

    def __init__(self, cpu_matcher, max_disparity, addr=GPU_STEREO_ADDR):
        self.cpu, self.maxdisp, self.addr = cpu_matcher, int(max_disparity), addr
        self.sock, self.down_until, self.used = None, 0., None

    def _ask(self, left, right):
        import socket
        import struct
        if self.sock is None:
            self.sock = socket.create_connection(self.addr, timeout=1.)
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        h, w = left.shape
        self.sock.sendall(struct.pack('<4sHHH', b'DSP1', h, w, self.maxdisp)
                          + np.ascontiguousarray(left, np.uint8).tobytes()
                          + np.ascontiguousarray(right, np.uint8).tobytes())
        head = self._recv(10)
        if struct.unpack('<4sHHH', head)[1] != h:
            raise OSError('gpu stereo refused the pair')
        return np.frombuffer(self._recv(h * w * 2), np.int16).reshape(h, w)

    def _recv(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise OSError('gpu stereo closed')
            buf += chunk
        return bytes(buf)

    def compute(self, left, right):
        import time
        if time.monotonic() >= self.down_until:
            try:
                out = self._ask(left, right)
                self.used = 'gpu'
                return out
            except (OSError, ValueError):
                if self.sock is not None:
                    self.sock.close()
                self.sock, self.down_until = None, time.monotonic() + self.RETRY_S
        self.used = 'cpu'
        return self.cpu.compute(left, right)


class StereoObstacle:
    """Compute disparity with OpenCV SGBM and classify the corridor."""

    def __init__(self, geometry, camera_height_m=.103, pitch_deg=DEFAULT_PITCH_DEG, lr_check=True, use_gpu=False,
                 highpass_px=None):
        import cv2
        self.cv2, self.geometry, self.camera_height = cv2, geometry, camera_height_m
        self.highpass_px = HIGHPASS_SIGMA_PX if highpass_px is None else highpass_px
        self.pitch_deg, self.lr_check = pitch_deg, lr_check
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=NUM_DISPARITIES, blockSize=5, P1=8 * 25, P2=32 * 25,
            disp12MaxDiff=1, uniquenessRatio=12, speckleWindowSize=60, speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        if use_gpu:
            self.matcher = GpuMatcher(self.matcher, NUM_DISPARITIES)

    def disparity(self, left_gray, right_gray):
        cv2 = self.cv2
        small = [cv2.resize(im, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
                 for im in (left_gray, right_gray)]
        matched = small
        if self.highpass_px > 0:
            # Each camera sets its own exposure: matching the fine pattern only (image minus its
            # blur) takes the left/right brightness difference out. The texture checks below
            # still look at the plain image.
            sigma = self.highpass_px * SCALE
            matched = [np.clip(im.astype(np.float32) - cv2.GaussianBlur(im.astype(np.float32), (0, 0), sigma)
                               + 128, 0, 255).astype(np.uint8) for im in small]
        pad = NUM_DISPARITIES
        padded = [cv2.copyMakeBorder(im, 0, 0, pad, 0, cv2.BORDER_REPLICATE) for im in matched]
        disparity = self.matcher.compute(*padded)[:, pad:].astype(np.float32) / 16
        self.last_raw = disparity.copy()           # before any filter: for near_fill()
        if self.lr_check:
            disparity = self._left_right_consistent(disparity, matched)
        # Reject matches on flat, textureless pixels: they are guesses.
        image = small[0].astype(np.float32)
        variance = cv2.boxFilter(image ** 2, -1, (7, 7)) - cv2.boxFilter(image, -1, (7, 7)) ** 2
        # Matches near the search limit (nearer than ~0.35 m) are mostly what
        # out-of-range surfaces and bad matches produce; they carry no usable distance.
        flat = variance < 25
        # ...unless the matcher filled a plain face evenly between its edges: a box's face
        # (variance ~0.5) came out left-right consistent and within 1 px over 9x9 at the box's
        # distance, and only its edges were kept (2026-12-16: 4 cells per view, 24 with these).
        smooth = smooth_disparity(disparity)
        disparity[(flat & ~smooth) | (disparity <= 0) | (disparity >= NUM_DISPARITIES - 10)] = np.nan
        # Horizontal edges only (a baseboard, a cabinet's foot): along a row they look the same
        # at every shift, so the match is a guess. School 2026-12-16 02:58: partitions and a
        # cabinet 1.5-2 m off were put 0.6-1.0 m ahead and marked on the route map; a box's
        # vertical edges keep their points.
        gx = cv2.Sobel(image, cv2.CV_32F, 1, 0, ksize=3)
        disparity[(cv2.boxFilter(gx ** 2, -1, (7, 7)) < MIN_ROW_GRADIENT_ENERGY) & ~(flat & smooth)] = np.nan
        return disparity

    def _left_right_consistent(self, disparity, small):
        """Keep left disparities that the right-image match points back to (within LR_MAX_DIFF_PX).

        The right disparity map is the same matcher run on the mirrored pair. SGBM's own
        disp12MaxDiff check let a ~2 m fire extinguisher through as 0.48 m (2026-12-10).
        """
        cv2, pad = self.cv2, NUM_DISPARITIES
        mirrored = [cv2.copyMakeBorder(cv2.flip(im, 1), 0, 0, pad, 0, cv2.BORDER_REPLICATE)
                    for im in (small[1], small[0])]
        right = cv2.flip(self.matcher.compute(*mirrored)[:, pad:], 1).astype(np.float32) / 16
        rows, cols = np.indices(disparity.shape)
        target = np.rint(cols - disparity).astype(int)
        ok = (disparity > 0) & (target >= 0) & (target < disparity.shape[1])
        consistent = np.zeros(disparity.shape, bool)
        consistent[ok] = np.abs(right[rows[ok], target[ok]] - disparity[ok]) <= LR_MAX_DIFF_PX
        return np.where(consistent, disparity, -1.).astype(np.float32)

    def filtered_disparity(self, left_gray, right_gray, info=None):
        """Disparity after the texture, left-right and ground-connected blob filters."""
        return ground_connected(self.disparity(left_gray, right_gray), self.geometry, self.camera_height,
                                self.pitch_deg, info=info)

    def check(self, left_gray, right_gray, check_distance_m):
        disparity = self.filtered_disparity(left_gray, right_gray)
        xyz, _, _ = points_from_disparity(disparity, self.geometry)
        result = corridor_clearance(xyz, self.camera_height, self.geometry['baseline'] / 2,
                                    check_distance_m, self.pitch_deg)
        result['valid_fraction'] = round(float(np.isfinite(disparity).mean()), 3)
        return result


def main():
    """Print the live corridor state once per second (no motors involved)."""
    import argparse
    from time import monotonic
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--distance', type=float, default=.60, help='corridor check distance (m)')
    parser.add_argument('--camera-height', type=float, default=.103)
    parser.add_argument('--camera-pitch', type=float, default=DEFAULT_PITCH_DEG,
                        help='downward camera tilt in degrees (floor is also fitted from data)')
    parser.add_argument('--save', type=Path,
                        help='also save the last left/right rectified images and depth view here')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('jetbot_stereo_obstacle_probe')
    pair = StereoPair(node, CameraInfo, Image, qos_profile_sensor_data, args.camera_height,
                      args.camera_pitch)
    last = 0.
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if monotonic() - last >= 1:
                last = monotonic()
                result = pair.check(args.distance)
                print({k: v for k, v in result.items() if k != 'stamp'}, flush=True)
                if args.save and 'stamp' in result:
                    pair.save(args.save)
    except KeyboardInterrupt:
        pass
    except Exception as error:      # SIGTERM (e.g. `timeout`) invalidates the context mid-spin
        if rclpy.ok():
            raise
        del error
    node.destroy_node()
    rclpy.try_shutdown()


class StereoPair:
    """Keep the latest rectified left/right frames and run the corridor check on demand."""

    def __init__(self, node, CameraInfo, Image, qos, camera_height_m, pitch_deg=DEFAULT_PITCH_DEG):
        import cv2
        self.cv2, self.camera_height, self.pitch_deg = cv2, camera_height_m, pitch_deg
        from collections import deque
        self.infos, self.checker = {}, None
        self.frames = {'left': deque(maxlen=4), 'right': deque(maxlen=4)}
        self.cache = (None, None)
        for side in ('left', 'right'):
            node.create_subscription(CameraInfo, f'/stereo/{side}/camera_info',
                                     lambda m, s=side: self.infos.__setitem__(s, m), qos)
            node.create_subscription(Image, f'/stereo/{side}/image_rect',
                                     lambda m, s=side: self.on_image(s, m), qos)
        self.updated = -math.inf

    def on_image(self, side, message):
        from time import monotonic
        if message.encoding not in ('bgr8', 'rgb8'):
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        self.frames[side].append((stamp, rows[:, :message.width * 3].reshape(message.height, message.width, 3)))
        self.updated = monotonic()

    def check(self, distance_m):
        """Latest corridor result, or dict(state='unknown', reason=...) when frames are unusable."""
        if self.checker is None:
            if not {'left', 'right'} <= set(self.infos):
                return dict(state='unknown', clearance_m=None, reason='no_camera_info')
            try:
                geometry = stereo_geometry(self.infos['left'].p, self.infos['right'].p,
                                           self.infos['left'].r)
            except ValueError:
                return dict(state='unknown', clearance_m=None, reason='bad_camera_info')
            self.checker = StereoObstacle(geometry, self.camera_height, self.pitch_deg)
        pair = newest_pair(list(self.frames['left']), list(self.frames['right']))
        if pair is None:
            return dict(state='unknown', clearance_m=None, reason='no_synchronized_pair')
        (tl, left), (tr, right) = pair
        key = (tl, tr, distance_m)
        if self.cache[0] == key:
            return self.cache[1]
        gray = [self.cv2.cvtColor(im, self.cv2.COLOR_BGR2GRAY) for im in (left, right)]
        result = self.checker.check(gray[0], gray[1], distance_m)
        result['stamp'] = max(tl, tr)
        self.cache = (key, result)
        self.last_gray = gray
        return result

    def save(self, folder):
        """Write the last checked pair and a colour depth view (black = no depth)."""
        cv2 = self.cv2
        folder.mkdir(parents=True, exist_ok=True)
        left, right = self.last_gray
        disparity = self.checker.disparity(left, right)
        view = np.zeros(disparity.shape + (3,), np.uint8)
        ok = np.isfinite(disparity)
        view[ok] = cv2.applyColorMap(
            np.uint8(np.clip(disparity[ok] / NUM_DISPARITIES * 255, 0, 255)).reshape(-1, 1),
            cv2.COLORMAP_TURBO).reshape(-1, 3)
        cv2.imwrite(str(folder / 'left_rect.png'), left)
        cv2.imwrite(str(folder / 'right_rect.png'), right)
        cv2.imwrite(str(folder / 'depth_view.png'), view)


if __name__ == '__main__':
    main()
