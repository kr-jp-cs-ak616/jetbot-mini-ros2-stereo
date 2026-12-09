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
CORRIDOR_HALF_WIDTH_M = .09    # JetBot Mini is ~13 cm wide; keep ~2.5 cm margin a side
OBSTACLE_MIN_HEIGHT_M = .03    # anything taller than 3 cm above the floor blocks the path
OBSTACLE_MAX_HEIGHT_M = .30    # ignore things above the robot (table edges, lamps)
FLOOR_TOLERANCE_M = .02
MIN_OBSTACLE_POINTS = 25
MIN_FLOOR_FRACTION = .25   # share of the floor strip that must be confirmed floor
NEAREST_FLOOR_M = .40      # the camera cannot see the floor closer than ~0.37 m
DEFAULT_PITCH_DEG = 2.8    # same downward tilt start_reference_localization.sh assumes
FLOOR_FIT_MIN_POINTS = 200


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
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    flat = camera_height_m - y
    near = np.flatnonzero((np.abs(flat) < .06) & (z > .3) & (z < 1.6) & (np.abs(x) < .6))
    if near.size < FLOOR_FIT_MIN_POINTS:
        return flat, False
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
        if abs(a) > .2 or abs(b) > .2 or abs(c - camera_height_m) > .04:
            continue
        count = int((np.abs(design @ (a, b, c) - target) < .012).sum())
        if count > best_count:
            best, best_count = (a, b, c), count
    if best is None or best_count < FLOOR_FIT_MIN_POINTS * sample.size / near.size:
        return flat, False
    inliers = np.abs(design @ best - target) < .012
    a, b, c = np.linalg.lstsq(design[inliers], target[inliers], rcond=None)[0]
    if abs(a) > .2 or abs(b) > .2 or abs(c - camera_height_m) > .04:
        return flat, False
    return a * z + b * x + c - y, True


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


class StereoObstacle:
    """Compute disparity with OpenCV SGBM and classify the corridor."""

    def __init__(self, geometry, camera_height_m=.094, pitch_deg=DEFAULT_PITCH_DEG):
        import cv2
        self.cv2, self.geometry, self.camera_height = cv2, geometry, camera_height_m
        self.pitch_deg = pitch_deg
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=NUM_DISPARITIES, blockSize=5, P1=8 * 25, P2=32 * 25,
            disp12MaxDiff=1, uniquenessRatio=12, speckleWindowSize=60, speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)

    def disparity(self, left_gray, right_gray):
        cv2 = self.cv2
        small = [cv2.resize(im, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
                 for im in (left_gray, right_gray)]
        pad = NUM_DISPARITIES
        padded = [cv2.copyMakeBorder(im, 0, 0, pad, 0, cv2.BORDER_REPLICATE) for im in small]
        disparity = self.matcher.compute(*padded)[:, pad:].astype(np.float32) / 16
        # Reject matches on flat, textureless pixels: they are guesses.
        image = small[0].astype(np.float32)
        variance = cv2.boxFilter(image ** 2, -1, (7, 7)) - cv2.boxFilter(image, -1, (7, 7)) ** 2
        # Matches near the search limit (nearer than ~0.35 m) are mostly what
        # out-of-range surfaces and bad matches produce; they carry no usable distance.
        disparity[(variance < 25) | (disparity <= 0) | (disparity >= NUM_DISPARITIES - 10)] = np.nan
        return disparity

    def check(self, left_gray, right_gray, check_distance_m):
        disparity = self.disparity(left_gray, right_gray)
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
    parser.add_argument('--camera-height', type=float, default=.094)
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
