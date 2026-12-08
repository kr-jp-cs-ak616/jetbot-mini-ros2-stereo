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


def corridor_clearance(points, camera_height_m, lens_offset_m, check_distance_m):
    """Classify the robot corridor ahead.

    Returns dict(clearance_m, state, obstacle_points, floor_fraction):
      state 'blocked'  - something stands in the corridor; clearance_m is its distance
      state 'clear'    - floor seen free out to check_distance_m and nothing in the way
      state 'unknown'  - not enough depth to tell (treat as blocked for driving)
    lens_offset_m is how far the robot centre line is to the right of the left lens.
    """
    xyz = np.asarray(points, dtype=float).reshape(-1, 3)
    lateral = xyz[:, 0] - lens_offset_m
    height = camera_height_m - xyz[:, 1]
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
                    floor_fraction=None)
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
                    obstacle_points=obstacle_points, floor_fraction=round(fraction, 2))
    return dict(clearance_m=None, state='unknown', obstacle_points=obstacle_points,
                floor_fraction=round(fraction, 2))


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

    def __init__(self, geometry, camera_height_m=.099):
        import cv2
        self.cv2, self.geometry, self.camera_height = cv2, geometry, camera_height_m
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
        # Matches pinned at the search limit are what anything nearer than ~0.33 m
        # (or a bad match) produces; they carry no usable distance.
        disparity[(variance < 25) | (disparity <= 0) | (disparity >= NUM_DISPARITIES - 4)] = np.nan
        return disparity

    def check(self, left_gray, right_gray, check_distance_m):
        disparity = self.disparity(left_gray, right_gray)
        xyz, _, _ = points_from_disparity(disparity, self.geometry)
        result = corridor_clearance(xyz, self.camera_height, self.geometry['baseline'] / 2,
                                    check_distance_m)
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
    parser.add_argument('--camera-height', type=float, default=.099)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('jetbot_stereo_obstacle_probe')
    pair = StereoPair(node, CameraInfo, Image, qos_profile_sensor_data, args.camera_height)
    last = 0.
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if monotonic() - last >= 1:
                last = monotonic()
                print(pair.check(args.distance), flush=True)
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

    def __init__(self, node, CameraInfo, Image, qos, camera_height_m):
        import cv2
        self.cv2, self.camera_height = cv2, camera_height_m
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
            self.checker = StereoObstacle(geometry, self.camera_height)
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
        return result


if __name__ == '__main__':
    main()
