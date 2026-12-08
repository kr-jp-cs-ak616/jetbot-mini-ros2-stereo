#!/usr/bin/env python3
"""Run ON THE NANO: the robot works out its own map position and reports it to the PC.

Everything here uses topics the Nano itself publishes, so no image has to cross
Wi-Fi and the position keeps being computed while the PC is unreachable:

* /stereo/left/image_raw/compressed (the Nano's own JPEG stream; --raw for an
  uncompressed image_raw) + camera_info: surveyed ArUco markers (22-25 in
  map2_room) seen steadily for about a second fix the position (x, y, yaw of
  the left lens, the same point the PC localization uses).
* /jetbot/status: between markers the applied motor PWM carries the position on
  (stopped: unchanged; A/D: rotation only; W/S: straight), with calibrated
  speeds. Its uncertainty grows with time since the last marker.

Reported to the PC at --rate Hz:
  /nano/pose       geometry_msgs/PoseWithCovarianceStamped, frame map
  /nano/pose_json  std_msgs/String: x_m, y_m, yaw_deg, source (marker|motor|none),
                   marker_id, since_marker_s, motion, std_m
and appended to --log on the Nano.

Self-contained (cv2, numpy, rclpy only) so it can be copied to the Nano with the
marker list: python3 nano_localizer.py --markers map2-markers.json
Never drives.
"""

import argparse
from collections import deque
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from time import monotonic

import numpy as np

MIN_OBSERVATIONS = 4
MAX_CORNER_JITTER_PX = 4.
MAX_FIX_SPREAD_M = .08
MAX_FIX_YAW_SPREAD_RAD = math.radians(8)
MAX_STEP_S = .3


# ---- markers ---------------------------------------------------------------
def load_markers(path):
    data = json.loads(Path(path).read_text())
    if data.get('frame_id', 'map') != 'map':
        raise ValueError('marker survey must be in the map frame')
    markers = {}
    for key, item in data['markers'].items():
        entry = dict(x_m=float(item['x_m']), y_m=float(item['y_m']),
                     normal_yaw_deg=float(item['normal_yaw_deg']), side_m=float(item['side_m']))
        if not all(map(math.isfinite, entry.values())) or not .02 <= entry['side_m'] <= .3:
            raise ValueError('invalid survey for marker %s' % key)
        markers[int(key)] = entry
    if not markers:
        raise ValueError('no markers in survey')
    return markers


def rodrigues(vector):
    theta = float(np.linalg.norm(vector))
    if theta < 1e-12:
        return np.eye(3)
    k = np.asarray(vector, dtype=float) / theta
    skew = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(theta) * skew + (1 - math.cos(theta)) * skew @ skew


def camera_pose(rotation_vector, center_optical, anchor):
    """Map x, y, yaw of the left lens from one marker observation (upright marker)."""
    yaw = math.radians(anchor['normal_yaw_deg'])
    normal = np.array([math.cos(yaw), math.sin(yaw), 0.])
    up = np.array([0., 0., 1.])
    map_from_tag = np.column_stack((np.cross(up, normal), up, normal))
    map_from_optical = map_from_tag @ rodrigues(rotation_vector).T
    forward = map_from_optical[:, 2]
    if map_from_optical[2, 1] > -.75 or abs(forward[2]) > .5:
        raise ValueError('not upright')
    center = np.array([anchor['x_m'], anchor['y_m'], 0.]) - map_from_optical @ np.asarray(center_optical, float)
    return float(center[0]), float(center[1]), math.atan2(forward[1], forward[0])


def stable_fix(observations, anchor):
    """Median pose of a still marker: (fix dict, None) or (None, reason)."""
    if len(observations) < MIN_OBSERVATIONS:
        return None, 'too_few_observations'
    corners = np.array([o['corners_px'] for o in observations])
    if np.linalg.norm(corners - np.median(corners, axis=0), axis=2).max() > MAX_CORNER_JITTER_PX:
        return None, 'moving'
    try:
        poses = np.array([camera_pose(o['rotation_vector_rad'], o['center_optical_m'], anchor)
                          for o in observations])
    except ValueError:
        return None, 'not_upright'
    x, y = np.median(poses[:, :2], axis=0)
    yaw = math.atan2(np.sin(poses[:, 2]).mean(), np.cos(poses[:, 2]).mean())
    deviation = np.arctan2(np.sin(poses[:, 2] - yaw), np.cos(poses[:, 2] - yaw))
    if (np.linalg.norm(poses[:, :2] - (x, y), axis=1).max() > MAX_FIX_SPREAD_M
            or np.abs(deviation).max() > MAX_FIX_YAW_SPREAD_RAD):
        return None, 'unstable'
    return dict(x=float(x), y=float(y), yaw=yaw, samples=len(observations),
                range_m=float(np.median([o['range_m'] for o in observations]))), None


# ---- motor state -----------------------------------------------------------
def motion_state(pwm):
    try:
        left, right = (float(v) for v in pwm)
    except (TypeError, ValueError):
        return 'stop'
    if left > 0 and right > 0:
        return 'forward'
    if left < 0 and right < 0:
        return 'backward'
    if left < 0 < right:
        return 'left'
    if left > 0 > right:
        return 'right'
    return 'stop'


def velocity(state, rates):
    return {'forward': (rates['forward'], 0.), 'backward': (-rates['backward'], 0.),
            'left': (0., math.radians(rates['left'])), 'right': (0., -math.radians(rates['right']))
            }.get(state, (0., 0.))


def integrate(pose, v, w, dt):
    x, y, yaw = pose
    if abs(w) < 1e-9:
        return x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw
    new_yaw = yaw + w * dt
    if abs(v) > 1e-9:
        r = v / w
        x, y = x + r * (math.sin(new_yaw) - math.sin(yaw)), y - r * (math.cos(new_yaw) - math.cos(yaw))
    return x, y, math.atan2(math.sin(new_yaw), math.cos(new_yaw))


def choose_solution(candidates, anchor, previous_yaw=None, ambiguity_ratio=2.):
    """Pick one of the two planar-marker PnP solutions, or None when it stays ambiguous.

    candidates: [(rms_px, rotation_vector, center_optical)] sorted by rms. A marker seen
    obliquely has two solutions with similar error (mirror flip about the marker plane);
    they give very different robot yaws. Keep the best one when it is clearly better;
    otherwise take the one closer to the tracked yaw, or drop the observation.
    """
    valid = []
    for rms, rvec, tvec in candidates:
        try:
            valid.append((rms, rvec, tvec, camera_pose(rvec, tvec, anchor)))
        except ValueError:
            continue
    if not valid:
        return None
    if len(valid) == 1 or valid[1][0] > ambiguity_ratio * max(valid[0][0], .05):
        return valid[0]
    if previous_yaw is None:
        return None

    def yaw_gap(item):
        d = item[3][2] - previous_yaw
        return abs(math.atan2(math.sin(d), math.cos(d)))
    return min(valid[:2], key=yaw_gap)


class PoseTracker:
    """Marker fixes reset the pose; motor states carry it on in between."""

    def __init__(self, rates, base_std=.03, std_per_second_moving=.05):
        self.rates, self.base_std, self.growth = rates, base_std, std_per_second_moving
        self.pose = None
        self.source = 'none'
        self.marker_id = None
        self.fix_time = None
        self.moving_time = 0.
        self.motion = 'stop'
        self.motion_seconds = {}   # time spent in each motor state since the last fix

    def set_motion(self, motion):
        self.motion = motion

    def advance(self, dt):
        dt = min(max(dt, 0.), MAX_STEP_S)
        if self.pose is None or self.motion == 'stop':
            return
        v, w = velocity(self.motion, self.rates)
        self.pose = integrate(self.pose, v, w, dt)
        self.moving_time += dt
        self.motion_seconds[self.motion] = self.motion_seconds.get(self.motion, 0.) + dt
        self.source = 'motor'

    def fix(self, marker_id, fix, now):
        self.pose = (fix['x'], fix['y'], fix['yaw'])
        self.marker_id, self.fix_time, self.moving_time, self.source = marker_id, now, 0., 'marker'
        self.motion_seconds = {}

    def std(self):
        return self.base_std + self.growth * self.moving_time

    def report(self, now):
        if self.pose is None:
            return dict(source='none')
        return dict(x_m=round(self.pose[0], 3), y_m=round(self.pose[1], 3),
                    yaw_deg=round(math.degrees(self.pose[2]), 1), source=self.source,
                    marker_id=self.marker_id, since_marker_s=round(now - self.fix_time, 1),
                    motion=self.motion, std_m=round(self.std(), 3))


# ---- ROS node --------------------------------------------------------------
def main():
    here = Path(__file__).resolve().parent
    default_markers = next((p for p in (here / 'map2-markers.json', here.parent / 'docs/markers/map2-markers.json')
                            if p.exists()), here / 'map2-markers.json')
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--markers', type=Path, default=default_markers)
    parser.add_argument('--rate', type=float, default=5., help='reports per second to the PC')
    parser.add_argument('--detect-rate', type=float, default=6., help='marker detections per second')
    parser.add_argument('--raw', action='store_true',
                        help='subscribe to /stereo/left/image_raw instead of its JPEG /compressed topic')
    parser.add_argument('--window', type=float, default=1., help='seconds of steady view for a fix')
    parser.add_argument('--max-marker-range', type=float, default=1.8)
    parser.add_argument('--forward-speed', type=float, default=.12, help='m/s at full PWM (calibrate)')
    parser.add_argument('--backward-speed', type=float, default=.12)
    parser.add_argument('--turn-left-rate', type=float, default=90., help='deg/s at full PWM (calibrate)')
    parser.add_argument('--turn-right-rate', type=float, default=90.)
    parser.add_argument('--log', type=Path, default=Path.home() / 'nano_pose_logs' /
                        ('nano-pose-%s.jsonl' % datetime.now().strftime('%Y%m%d-%H%M%S')))
    args = parser.parse_args()
    markers = load_markers(args.markers)
    tracker = PoseTracker(dict(forward=args.forward_speed, backward=args.backward_speed,
                               left=args.turn_left_rate, right=args.turn_right_rate))

    import cv2
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from std_msgs.msg import String

    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    if hasattr(aruco, 'ArucoDetector'):
        parameters = aruco.DetectorParameters()
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        detect = aruco.ArucoDetector(dictionary, parameters).detectMarkers
    else:
        parameters = aruco.DetectorParameters_create()
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX

        def detect(gray):
            return aruco.detectMarkers(gray, dictionary, parameters=parameters)

    rclpy.init()
    node = rclpy.create_node('nano_localizer')
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/nano/pose', 10)
    json_pub = node.create_publisher(String, '/nano/pose_json', 10)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    log = open(str(args.log), 'a')
    state = dict(info=None, last_detect=0., last_status=None, windows={})

    def record(event, **fields):
        line = json.dumps(dict(time_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ'),
                               event=event, **fields), ensure_ascii=False)
        log.write(line + '\n')
        log.flush()
        if event != 'pose':
            print(line, flush=True)

    def on_info(message):
        if message.distortion_model == 'plumb_bob' and min(message.k[0], message.k[4]) > 0:
            state['info'] = message

    def observe(gray, k, d, marker_id, quad):
        side = markers[marker_id]['side_m']
        pixels = quad.reshape(4, 2).astype(np.float64)
        h, w = gray.shape
        if pixels.min() < 5 or pixels[:, 0].max() > w - 6 or pixels[:, 1].max() > h - 6:
            return None
        half = side / 2
        target = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
        count, rvecs, tvecs, _ = cv2.solvePnPGeneric(target, pixels, k, d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        for rvec, tvec in zip(rvecs[:count], tvecs[:count]):
            if tvec[2, 0] <= 0:
                continue
            projected = cv2.projectPoints(target, rvec, tvec, k, d)[0].reshape(4, 2)
            rms = float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))))
            candidates.append((rms, rvec.ravel(), tvec.ravel()))
        candidates.sort(key=lambda c: c[0])
        previous_yaw = tracker.pose[2] if tracker.pose is not None else None
        chosen = choose_solution(candidates, markers[marker_id], previous_yaw)
        if chosen is None or chosen[0] > 2:
            return None
        _, rvec, tvec, _ = chosen
        tvec = tvec.reshape(3, 1)
        rng = float(np.linalg.norm(tvec))
        if rng > args.max_marker_range:
            return None
        return dict(corners_px=pixels.tolist(), center_optical_m=tvec.ravel().tolist(),
                    rotation_vector_rad=np.asarray(rvec).ravel().tolist(), range_m=rng)

    def to_gray(message):
        if isinstance(message, CompressedImage):
            return cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if message.encoding not in ('bgr8', 'rgb8', 'mono8'):
            return None
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        if message.encoding == 'mono8':
            return rows[:, :message.width]
        color = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
        return cv2.cvtColor(color, cv2.COLOR_BGR2GRAY if message.encoding == 'bgr8' else cv2.COLOR_RGB2GRAY)

    def on_image(message):
        now = monotonic()
        info = state['info']
        if info is None or now - state['last_detect'] < 1. / args.detect_rate:
            return
        state['last_detect'] = now
        gray = to_gray(message)
        if gray is None or gray.shape != (info.height, info.width):
            return
        corners, ids, _ = detect(gray)
        if ids is None:
            return
        k, d = np.asarray(info.k).reshape(3, 3), np.asarray(info.d)
        ids = [int(i) for i in ids.ravel()]
        for marker_id, quad in zip(ids, corners):
            if marker_id in markers and ids.count(marker_id) == 1:
                obs = observe(gray, k, d, marker_id, quad)
                if obs is not None:
                    state['windows'].setdefault(marker_id, deque()).append((now, obs))
        best = None
        for marker_id, window in list(state['windows'].items()):
            while window and now - window[0][0] > args.window:
                window.popleft()
            if not window:
                del state['windows'][marker_id]
                continue
            fix, _ = stable_fix([o for _, o in window], markers[marker_id])
            if fix is not None and (best is None or fix['range_m'] < best[1]['range_m']):
                best = (marker_id, fix)
        if best is not None:
            marker_id, fix = best
            before = tracker.pose
            motion_seconds = {k: round(v, 2) for k, v in tracker.motion_seconds.items()}
            tracker.fix(marker_id, fix, now)
            state['windows'].pop(marker_id, None)
            correction = None if before is None else math.hypot(fix['x'] - before[0], fix['y'] - before[1])
            record('marker_fix', marker_id=marker_id, x_m=round(fix['x'], 3), y_m=round(fix['y'], 3),
                   yaw_deg=round(math.degrees(fix['yaw']), 1), range_m=round(fix['range_m'], 3),
                   correction_cm=None if correction is None else round(correction * 100, 1),
                   predicted_yaw_deg=None if before is None else round(math.degrees(before[2]), 1),
                   motion_s=motion_seconds)

    def on_status(message):
        now = monotonic()
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(report, dict):
            return
        if state['last_status'] is not None:
            tracker.advance(now - state['last_status'])
        state['last_status'] = now
        tracker.set_motion(motion_state(report.get('pwm')) if report.get('enabled', True) else 'stop')

    def publish():
        now = monotonic()
        report = tracker.report(now)
        json_pub.publish(String(data=json.dumps(report, ensure_ascii=False)))
        record('pose', **report)
        if tracker.pose is None:
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        x, y, yaw = tracker.pose
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.] * 36
        cov[0] = cov[7] = tracker.std() ** 2
        cov[35] = math.radians(3 + 10 * tracker.moving_time) ** 2
        msg.pose.covariance = cov
        pose_pub.publish(msg)

    node.create_subscription(CameraInfo, '/stereo/left/camera_info', on_info, qos_profile_sensor_data)
    if args.raw:
        node.create_subscription(Image, '/stereo/left/image_raw', on_image, qos_profile_sensor_data)
    else:
        node.create_subscription(CompressedImage, '/stereo/left/image_raw/compressed', on_image,
                                 qos_profile_sensor_data)
    node.create_subscription(String, '/jetbot/status', on_status, 10)
    node.create_timer(1. / args.rate, publish)
    record('start', markers=sorted(markers))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        record('stop')
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
