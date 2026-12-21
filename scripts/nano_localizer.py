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
* /nano/imu (nano_imu.py, BNO055): while it is fresh, the heading between markers
  comes from the gyro turned about the measured vertical (tilted mounting and
  axis signs need no setup), and the motor state only gives the straight speed.
  Gyro bias is learned while the motors are stopped. Without /nano/imu (or
  --no-imu) the motor-state turn rates are used as before.

Reported to the PC at --rate Hz:
  /nano/pose       geometry_msgs/PoseWithCovarianceStamped, frame map
  /nano/pose_json  std_msgs/String: x_m, y_m, yaw_deg, source (marker|motor|imu|none),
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
IMU_TIMEOUT_S = .5
BIAS_TIME_CONSTANT_S = 5.
STALE_MIN_TURN_DEG = 15.   # a fix after an IMU turn this big that puts the robot back where it
STALE_TOL_DEG = 8.         # stood before the turn (within this, or a quarter of the turn) is
                           # an old camera frame: 2026-12-17 03:19-03:20, 11 fixes in a minute
                           # undid each turn and the depth marks landed on the open floor
FAR_CHECK_M = 1.8          # a fix from a marker this far that moves the pose by more than
FAR_JUMP_M = .25           # this (or 2 std) waits for a second marker that agrees: 2026-12-17
FAR_AGREE_M = .25          # 03:42:29 marker 27 at 2.2 m moved the robot 0.76 m off, and the
FAR_AGREE_S = 5.           # near markers 28/29 put it back 5 s later (the web map jumped)
FAR_NOISE_PER_M = .08      # a far fix is blended with the pose by their std (Kalman weight), this std
                           # per metre of range: fixes from 2.3-3.3 m were 0.2-0.3 m off the next
                           # near fix (2026-12-17 05:28-05:29), and each one snapped the web map
YAW_FIX_STD_DEG = 1.5       # heading from one marker view: this, plus YAW_FIX_STD_PER_M per metre:
YAW_FIX_STD_PER_M = 1.5     # 15 cm markers put the heading 3-7 deg off from 1.5-2 m (2026-12-21 survey:
                            # marker 26 measured 19 cm off through marker 30), and every fix moved the
                            # robot sideways by range x that angle
YAW_IMU_STD_PER_DEG = .03   # the IMU heading since the last fix: this per degree turned,
YAW_IMU_STD_PER_S = .05     # ... and this (deg) per second of motion
YAW_BLEND_MAX_DEG = 15.     # a fix this far off the IMU heading is taken as it is (picked up, IMU lost)
LOST_STD_M = .35           # ... unless the pose is this poor anyway
MAX_BIAS_RAD_S = math.radians(1.5)     # faster than this while stopped is a real turn (pushed, coasting)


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


def stale_view(predicted_yaw, fix_yaw, imu_turn_deg):
    """True when a fix shows the heading from before the last IMU turn (radians in, degrees
    for the turn): the camera frames lag the motion, so the fix would undo the turn."""
    if imu_turn_deg is None or predicted_yaw is None or abs(imu_turn_deg) < STALE_MIN_TURN_DEG:
        return False
    error = math.degrees(math.atan2(math.sin(fix_yaw - predicted_yaw), math.cos(fix_yaw - predicted_yaw)))
    return abs(error + imu_turn_deg) < max(STALE_TOL_DEG, .25 * abs(imu_turn_deg))


def far_jump(fix, marker_id, before, std, pending, now):
    """None to apply the fix, or why to hold it. pending: the last held far fix
    (marker_id, x, y, time) or None; a second marker that agrees with it lets both through."""
    if before is None or fix.get('range_m', 0.) <= FAR_CHECK_M or std > LOST_STD_M:
        return None
    if math.hypot(fix['x'] - before[0], fix['y'] - before[1]) <= max(FAR_JUMP_M, 2 * std):
        return None
    if (pending is not None and pending[0] != marker_id and now - pending[3] <= FAR_AGREE_S
            and math.hypot(fix['x'] - pending[1], fix['y'] - pending[2]) <= FAR_AGREE_M):
        return None
    return 'far_jump'


def blend_far(fix, before, std):
    """A fix from beyond FAR_CHECK_M moved only part way: weight std^2 / (std^2 + noise^2)."""
    if before is None or fix.get('range_m', 0.) <= FAR_CHECK_M:
        return fix
    noise = FAR_NOISE_PER_M * fix['range_m']
    w = std ** 2 / (std ** 2 + noise ** 2)
    dyaw = math.atan2(math.sin(fix['yaw'] - before[2]), math.cos(fix['yaw'] - before[2]))
    return dict(fix, x=before[0] + w * (fix['x'] - before[0]), y=before[1] + w * (fix['y'] - before[1]),
                yaw=before[2] + w * dyaw, std_m=math.sqrt(w) * noise, weight=w)


def marker_in_map(pose, observations):
    """Where the marker stands (map x, y, normal yaw in degrees) seen from the lens pose
    (x, y, yaw): the marker survey (--trust) for markers on partitions that get moved."""
    x, y, yaw = pose
    t = np.median(np.array([o['center_optical_m'] for o in observations]), axis=0)
    fwd, right = float(t[2]), float(t[0])
    normals = [rodrigues(o['rotation_vector_rad'])[:, 2] for o in observations]
    rel = math.atan2(np.median([-n[0] for n in normals]), np.median([n[2] for n in normals]))
    return (x + fwd * math.cos(yaw) + right * math.sin(yaw), y + fwd * math.sin(yaw) - right * math.cos(yaw),
            math.degrees(math.atan2(math.sin(yaw + rel), math.cos(yaw + rel))))


def blend_yaw(fix, before, marker_xy, pose_yaw_std_deg):
    """The fix with its heading pulled toward the IMU heading by their std (marker: YAW_FIX_STD_DEG
    + per metre of range), and its position turned with it about the marker (the position comes from
    the same marker angle). Returns (fix, weight of the marker heading)."""
    if before is None or pose_yaw_std_deg is None:
        return fix, 1.
    err = math.atan2(math.sin(fix['yaw'] - before[2]), math.cos(fix['yaw'] - before[2]))
    if abs(math.degrees(err)) > YAW_BLEND_MAX_DEG:
        return fix, 1.
    sm = YAW_FIX_STD_DEG + YAW_FIX_STD_PER_M * fix.get('range_m', 1.)
    w = pose_yaw_std_deg ** 2 / (pose_yaw_std_deg ** 2 + sm ** 2 + 1e-12)
    d = -(1. - w) * err                        # turn the fix this much back toward the IMU heading
    c, s_ = math.cos(d), math.sin(d)
    mx, my = marker_xy
    dx, dy = fix['x'] - mx, fix['y'] - my
    # Not below YAW_FIX_STD_DEG: views of one marker share its error, so many of them in a row
    # are not worth more than one.
    fused = max(math.sqrt(1. / (1. / max(pose_yaw_std_deg, 1e-3) ** 2 + 1. / sm ** 2)), YAW_FIX_STD_DEG)
    return dict(fix, x=mx + c * dx - s_ * dy, y=my + s_ * dx + c * dy, yaw=fix['yaw'] + d,
                yaw_std_deg=fused), w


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


# ---- IMU -------------------------------------------------------------------
def update_up(up, accel, alpha=.05):
    """Low-pass unit vertical (sensor axes) from the accelerometer; keeps the old one
    while the acceleration is far from 1 g (bumps, hard starts)."""
    norm = math.sqrt(sum(a * a for a in accel))
    if not 7. < norm < 12.5:
        return up
    new = tuple(a / norm for a in accel)
    if up is None:
        return new
    mixed = tuple(u + alpha * (n - u) for u, n in zip(up, new))
    length = math.sqrt(sum(m * m for m in mixed))
    return tuple(m / length for m in mixed)


def vertical_rate(gyro, up):
    """Yaw rate (rad/s, counter-clockwise seen from above) = gyro about the vertical."""
    return sum(g * u for g, u in zip(gyro, up))


HEAD_ON_FLIP_DEG = 8.       # both PnP solutions within this yaw: no real ambiguity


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
    flip = valid[1][3][2] - valid[0][3][2]
    if abs(math.atan2(math.sin(flip), math.cos(flip))) <= math.radians(HEAD_ON_FLIP_DEG):
        return valid[0]           # seen head-on: the two solutions nearly agree, either is fine
    if previous_yaw is None:
        return None

    def yaw_gap(item):
        d = item[3][2] - previous_yaw
        return abs(math.atan2(math.sin(d), math.cos(d)))
    return min(valid[:2], key=yaw_gap)


FAR_FIX_FROM_M = 1.            # fixes beyond this start less trusted:
FAR_FIX_STD_PER_M = .03        # +3 cm std per metre past it (2 m: 6 cm, 2.3 m: 7 cm)


def fix_std(base_std, range_m):
    """Position std right after a marker fix: a far marker is only a few dozen pixels wide."""
    if range_m is None:
        return base_std
    return base_std + FAR_FIX_STD_PER_M * max(range_m - FAR_FIX_FROM_M, 0.)


class PoseTracker:
    """Marker fixes reset the pose; the IMU (heading) and motor states carry it on in between."""

    # Position std grows with driving, not with in-place turns. 0.05 m per second of any
    # motion was ~4x the error seen at re-fixes on 2026-12-10 (0.02-0.04 m after ~0.26 m
    # forward) and grew on turns, so a pose fixed before a run was untrusted after a few
    # turns. 0.025 per driving second (~0.2 m per metre, ~2x what was seen); turns 0.005/s.
    def __init__(self, rates, base_std=.03, std_per_second_moving=.025, gyro_scale=1.,
                 std_per_second_turning=.005):
        self.rates, self.base_std, self.growth = rates, base_std, std_per_second_moving
        self.fix_std = base_std
        self.yaw_fix_std = None   # deg, heading std at the last fix (None: no IMU blend yet)
        self.turn_growth = std_per_second_turning
        self.gyro_scale = gyro_scale
        self.imu_time = None
        self.gyro_bias = 0.
        self.imu_turn = 0.        # radians integrated from the IMU since the last fix
        self.pose = None
        self.source = 'none'
        self.marker_id = None
        self.fix_time = None
        self.moving_time = 0.
        self.driving_time = 0.    # forward/backward seconds since the last fix
        self.motion = 'stop'
        self.motion_seconds = {}   # time spent in each motor state since the last fix

    def set_motion(self, motion):
        self.motion = motion

    def imu_fresh(self, now):
        return self.imu_time is not None and now - self.imu_time < IMU_TIMEOUT_S

    def imu_rate(self, rate, now):
        """One IMU sample: yaw rate (rad/s, CCW) at monotonic time now."""
        dt = 0. if self.imu_time is None else min(max(now - self.imu_time, 0.), MAX_STEP_S)
        self.imu_time = now
        if self.motion == 'stop' and abs(rate - self.gyro_bias) < MAX_BIAS_RAD_S:
            self.gyro_bias += min(dt / BIAS_TIME_CONSTANT_S, 1.) * (rate - self.gyro_bias)
        if self.pose is None or dt == 0.:
            return
        turn = (rate - self.gyro_bias) * self.gyro_scale * dt
        x, y, yaw = self.pose
        yaw += turn
        self.pose = (x, y, math.atan2(math.sin(yaw), math.cos(yaw)))
        self.imu_turn += turn

    def advance(self, dt, now=None):
        dt = min(max(dt, 0.), MAX_STEP_S)
        if self.pose is None or self.motion == 'stop':
            return
        v, w = velocity(self.motion, self.rates)
        imu = now is not None and self.imu_fresh(now)
        if imu:
            w = 0.                # heading comes from imu_rate
        self.pose = integrate(self.pose, v, w, dt)
        self.moving_time += dt
        if self.motion in ('forward', 'backward'):
            self.driving_time += dt
        self.motion_seconds[self.motion] = self.motion_seconds.get(self.motion, 0.) + dt
        self.source = 'imu' if imu else 'motor'

    def seed(self, x, y, yaw, now, replace=False):
        """A start pose for a room without markers (nano_drive.sh home map): when no fix
        exists, or with replace when the pose came from an earlier seed (each run starts
        from the hand-placed start), never over a marker fix. nano_autonomy's --pose-hint
        then sets the real start; this keeps the map view at the same place."""
        if self.pose is not None and not (replace and self.marker_id == 'seed'):
            return False
        self.fix('seed', dict(x=x, y=y, yaw=yaw), now)
        self.source = 'seed'
        return True

    def fix(self, marker_id, fix, now):
        self.pose = (fix['x'], fix['y'], fix['yaw'])
        self.marker_id, self.fix_time, self.moving_time, self.source = marker_id, now, 0., 'marker'
        self.driving_time = 0.
        self.motion_seconds = {}
        self.imu_turn = 0.
        self.fix_std = fix.get('std_m') or fix_std(self.base_std, fix.get('range_m'))
        self.yaw_fix_std = fix.get('yaw_std_deg', YAW_FIX_STD_DEG + YAW_FIX_STD_PER_M * fix.get('range_m', 1.)
                                   if 'range_m' in fix else None)

    def yaw_std(self, now):
        """Heading std (deg) now, or None when the IMU does not carry the heading."""
        if self.yaw_fix_std is None or not self.imu_fresh(now):
            return None
        return (self.yaw_fix_std + YAW_IMU_STD_PER_DEG * abs(math.degrees(self.imu_turn))
                + YAW_IMU_STD_PER_S * self.moving_time)

    def std(self):
        return (self.fix_std + self.growth * self.driving_time
                + self.turn_growth * (self.moving_time - self.driving_time))

    def report(self, now):
        if self.pose is None:
            return dict(source='none')
        return dict(x_m=round(self.pose[0], 3), y_m=round(self.pose[1], 3),
                    yaw_deg=round(math.degrees(self.pose[2]), 1), source=self.source,
                    marker_id=self.marker_id, since_marker_s=round(now - self.fix_time, 1),
                    motion=self.motion, std_m=round(self.std(), 3),
                    imu=self.imu_time is not None and self.imu_fresh(now),
                    gyro_bias_dps=round(math.degrees(self.gyro_bias), 3))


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
    # 1.8 rejected marker 25 at 2.0 m (2026-12-11); 2.3 rejected markers 27/28 at 2.9-4.1 m
    # (2026-12-16 02:33) while the dead-reckoned pose drifted 55 cm: a far fix (std +3 cm/m
    # past 1 m) beats none.
    parser.add_argument('--max-marker-range', type=float, default=4.2)
    parser.add_argument('--near-marker-range', type=float, default=2.3,
                        help='markers farther than this fix the pose only when its std is past --far-fix-below-std')
    parser.add_argument('--far-fix-below-std', type=float, default=.15)
    parser.add_argument('--forward-speed', type=float, default=.12, help='m/s at full PWM (calibrate)')
    parser.add_argument('--backward-speed', type=float, default=.12)
    parser.add_argument('--turn-left-rate', type=float, default=90., help='deg/s at full PWM (calibrate)')
    parser.add_argument('--turn-right-rate', type=float, default=90.)
    parser.add_argument('--gyro-scale', type=float, default=.97,
                        help='IMU turn x this (2026-12-10 full turns, both ways: the BNO055 read ~3%% too much)')
    parser.add_argument('--no-imu', action='store_true', help='ignore /nano/imu (motor-state turn rates only)')
    parser.add_argument('--trust', default='',
                        help='marker survey: only these ids (e.g. 26,27) fix the pose; every steady view of '
                             'any marker is logged as marker_seen with where it stands from the pose')
    parser.add_argument('--log', type=Path, default=Path.home() / 'nano_pose_logs' /
                        ('nano-pose-%s.jsonl' % datetime.now().strftime('%Y%m%d-%H%M%S')))
    args = parser.parse_args()
    markers = load_markers(args.markers)
    trust = {int(v) for v in args.trust.split(',') if v.strip()}
    tracker = PoseTracker(dict(forward=args.forward_speed, backward=args.backward_speed,
                               left=args.turn_left_rate, right=args.turn_right_rate),
                          gyro_scale=args.gyro_scale)

    import cv2
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu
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
    state = dict(info=None, last_detect=0., last_status=None, windows={}, up=None, imu_seen=False, rejects={})

    def record(event, **fields):
        line = json.dumps(dict(time_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ'),
                               event=event, **fields), ensure_ascii=False)
        log.write(line + '\n')
        log.flush()
        if event != 'pose':
            print(line, flush=True)

    def reject(marker_id, why, now, **fields):
        """Why a seen marker gave no fix, at most once per 2 s per marker and reason
        (2026-12-10 17:22: marker 25 was in view at 1.3 m and no fix came, reason unknown)."""
        key = (marker_id, why.split('_')[0])
        if now - state['rejects'].get(key, -1e9) >= 2.:
            state['rejects'][key] = now
            record('marker_reject', marker_id=marker_id, reason=why, **fields)

    def on_info(message):
        if message.distortion_model == 'plumb_bob' and min(message.k[0], message.k[4]) > 0:
            state['info'] = message

    def observe(gray, k, d, marker_id, quad):
        side = markers[marker_id]['side_m']
        pixels = quad.reshape(4, 2).astype(np.float64)
        h, w = gray.shape
        if pixels.min() < 5 or pixels[:, 0].max() > w - 6 or pixels[:, 1].max() > h - 6:
            state['why'] = 'at_image_edge'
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
            state['why'] = 'ambiguous_flip' if chosen is None else 'reprojection_%.1fpx' % chosen[0]
            return None
        _, rvec, tvec, _ = chosen
        tvec = tvec.reshape(3, 1)
        rng = float(np.linalg.norm(tvec))
        if rng > args.max_marker_range:
            state['why'] = 'too_far_%.2fm' % rng
            return None
        if rng > args.near_marker_range and tracker.pose is not None and tracker.std() < args.far_fix_below_std:
            # Far markers only when the pose is already poor: 2026-12-16 02:35 fixes from
            # markers 27 (2.6 m) and 28 (3.3 m) disagreed by 37 cm / 35 deg, and each one moved
            # the robot on the map. A pose that is still good keeps waiting for a near marker.
            state['why'] = 'far_%.2fm_pose_ok' % rng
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
                else:
                    reject(marker_id, state.pop('why', 'unknown'), now)
        best = None
        for marker_id, window in list(state['windows'].items()):
            while window and now - window[0][0] > args.window:
                window.popleft()
            if not window:
                del state['windows'][marker_id]
                continue
            fix, why = stable_fix([o for _, o in window], markers[marker_id])
            if fix is None and why != 'too_few_observations':
                reject(marker_id, why, now, samples=len(window),
                       range_m=round(float(np.median([o['range_m'] for _, o in window])), 3))
            if fix is not None and trust and tracker.pose is not None:
                mx, my, myaw = marker_in_map(tracker.pose, [o for _, o in window])
                record('marker_seen', marker_id=marker_id, x_m=round(mx, 3), y_m=round(my, 3),
                       normal_yaw_deg=round(myaw, 1), range_m=round(fix['range_m'], 3),
                       pose=[round(tracker.pose[0], 3), round(tracker.pose[1], 3),
                             round(math.degrees(tracker.pose[2]), 1)],
                       std_m=round(tracker.std(), 3), fixed_by=tracker.marker_id,
                       driving_s=round(tracker.driving_time, 2), motion=tracker.motion)
            if trust and marker_id not in trust:
                continue
            if fix is not None and (best is None or fix['range_m'] < best[1]['range_m']):
                best = (marker_id, fix)
        if best is not None:
            marker_id, fix = best
            before = tracker.pose
            motion_seconds = {k: round(v, 2) for k, v in tracker.motion_seconds.items()}
            imu_turn_deg = round(math.degrees(tracker.imu_turn), 1) if tracker.imu_fresh(now) else None
            if before is not None and stale_view(before[2], fix['yaw'], imu_turn_deg):
                state['windows'].pop(marker_id, None)
                state['stale_time'] = now
                reject(marker_id, 'stale_view', now, yaw_deg=round(math.degrees(fix['yaw']), 1),
                       predicted_yaw_deg=round(math.degrees(before[2]), 1), imu_turn_deg=imu_turn_deg)
                return
            why = far_jump(fix, marker_id, before, tracker.std(), state.get('far_pending'), now)
            if why:
                state['windows'].pop(marker_id, None)
                state['far_pending'] = (marker_id, fix['x'], fix['y'], now)
                reject(marker_id, why, now, x_m=round(fix['x'], 3), y_m=round(fix['y'], 3),
                       range_m=round(fix['range_m'], 3), std_m=round(tracker.std(), 3))
                return
            state['far_pending'] = None
            m = markers[marker_id]
            fix, yaw_w = blend_yaw(fix, before, (m['x_m'], m['y_m']), tracker.yaw_std(now))
            fix = blend_far(fix, before, tracker.std())
            tracker.fix(marker_id, fix, now)
            state['windows'].pop(marker_id, None)
            correction = None if before is None else math.hypot(fix['x'] - before[0], fix['y'] - before[1])
            record('marker_fix', marker_id=marker_id, x_m=round(fix['x'], 3), y_m=round(fix['y'], 3),
                   yaw_deg=round(math.degrees(fix['yaw']), 1), range_m=round(fix['range_m'], 3),
                   weight=round(fix.get('weight', 1.), 2), yaw_weight=round(yaw_w, 2),
                   correction_cm=None if correction is None else round(correction * 100, 1),
                   predicted_yaw_deg=None if before is None else round(math.degrees(before[2]), 1),
                   motion_s=motion_seconds, imu_turn_deg=imu_turn_deg)

    def on_status(message):
        now = monotonic()
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(report, dict):
            return
        if state['last_status'] is not None:
            tracker.advance(now - state['last_status'], now)
        state['last_status'] = now
        tracker.set_motion(motion_state(report.get('pwm')) if report.get('enabled', True) else 'stop')

    def on_imu(message):
        a, g = message.linear_acceleration, message.angular_velocity
        state['up'] = update_up(state['up'], (a.x, a.y, a.z))
        if state['up'] is None:
            return
        if not state['imu_seen']:
            state['imu_seen'] = True
            record('imu_start', up=[round(u, 3) for u in state['up']])
        tracker.imu_rate(vertical_rate((g.x, g.y, g.z), state['up']), monotonic())

    def publish():
        now = monotonic()
        report = tracker.report(now)
        if 'stale_time' in state:
            report['camera_stale_s'] = round(now - state['stale_time'], 1)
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

    def on_seed(message):
        try:
            d = json.loads(message.data)
            seeded = tracker.seed(float(d['x_m']), float(d['y_m']), math.radians(float(d.get('yaw_deg', 0.))),
                                  monotonic(), replace=bool(d.get('replace')))
        except (ValueError, KeyError, TypeError):
            return
        record('seed_pose', applied=seeded, **{k: d.get(k) for k in ('x_m', 'y_m', 'yaw_deg')})

    node.create_subscription(String, '/nano/seed_pose', on_seed, 10)
    if not args.no_imu:
        node.create_subscription(Imu, '/nano/imu', on_imu, qos_profile_sensor_data)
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
