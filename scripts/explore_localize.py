#!/usr/bin/env python3
"""Wander without hitting walls and localize only when a surveyed ArUco marker is seen.

Obstacle avoidance does not use the map or the pose: by default the stereo
camera's own depth decides whether the corridor ahead is free (see
stereo_obstacle.py); --obstacle-source wall_scan uses /partition/wall_scan as
before. The robot moves in short steps: look (stopped), then either a short
forward step when free floor is confirmed ahead, or a short turn in place.
A stable marker seen while stopped is converted to a map pose and sent to
/initialpose; between markers the position is simply not tracked.

Without --execute it only reports what it would do and never enables motors.
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import random
from time import monotonic

import numpy as np

FRONT_HALF_ANGLE_DEG = 20.
STOP_DISTANCE_M = .45
FORWARD_START_DISTANCE_M = .60
SCAN_TIMEOUT_S = .65
FRAME_TIMEOUT_S = .4
STATUS_TIMEOUT_S = .5
MIN_FIX_OBSERVATIONS = 6
MAX_CORNER_JITTER_PX = 4.
MAX_FIX_SPREAD_M = .08
MAX_FIX_YAW_SPREAD_RAD = math.radians(8)


def load_markers(path):
    """Read surveyed markers: {id: {x_m, y_m, normal_yaw_deg, side_m}} in the map frame."""
    data = json.loads(Path(path).read_text())
    if data.get('frame_id', 'map') != 'map':
        raise ValueError('marker survey must be in the map frame')
    markers = {}
    for key, item in data['markers'].items():
        if 'center_map_xyz_m' in item:
            x, y = item['center_map_xyz_m'][:2]
            nx, ny = item['normal_xy']
            yaw = math.degrees(math.atan2(ny, nx))
        else:
            x, y, yaw = item['x_m'], item['y_m'], item['normal_yaw_deg']
        entry = dict(x_m=float(x), y_m=float(y), normal_yaw_deg=float(yaw), side_m=float(item['side_m']))
        if not all(map(math.isfinite, entry.values())) or not .02 <= entry['side_m'] <= .3:
            raise ValueError(f'invalid survey for marker {key}')
        markers[int(key)] = entry
    if not markers:
        raise ValueError('no markers in survey')
    return markers


def front_clearance(ranges, angle_min, angle_increment, range_min, range_max):
    """Nearest confirmed wall within ±20°, or None when the forward view is incomplete."""
    ranges = np.asarray(ranges, dtype=float)
    angles = np.degrees(angle_min + angle_increment * np.arange(len(ranges)))
    front = np.abs(angles) <= FRONT_HALF_ANGLE_DEG + .1
    values = ranges[front]
    expected = int(2 * FRONT_HALF_ANGLE_DEG / math.degrees(angle_increment)) - 1
    if (front.sum() < expected or not np.isfinite(values).all()
            or np.any(values < range_min) or np.any(values > range_max)):
        return None
    return float(values.min())


def side_openness(ranges, angle_min, angle_increment, range_max):
    """Mean range on the left (positive angles) and right; missing beams count as open."""
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    filled = np.where(np.isfinite(ranges), ranges, range_max)
    left, right = filled[angles > 0], filled[angles < 0]
    return (float(left.mean()) if left.size else 0.), (float(right.mean()) if right.size else 0.)


def choose_step(clearance, openness, previous_turn, rng):
    """Return ('forward', 0) or ('turn', ±1); +1 turns left (counter-clockwise)."""
    if clearance is not None and clearance > FORWARD_START_DISTANCE_M:
        return 'forward', 0
    if previous_turn:
        return 'turn', previous_turn
    if openness is not None:
        left, right = openness
        if abs(left - right) > .1:
            return 'turn', 1 if left > right else -1
    return 'turn', rng.choice((-1, 1))


def rodrigues(vector):
    theta = float(np.linalg.norm(vector))
    if theta < 1e-12:
        return np.eye(3)
    k = np.asarray(vector, dtype=float) / theta
    skew = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(theta) * skew + (1 - math.cos(theta)) * skew @ skew


def camera_pose(observation, anchor):
    """Map X, Y, yaw of stereo_camera_link (left lens); same model as aruco_initial_pose.py."""
    yaw = math.radians(anchor['normal_yaw_deg'])
    normal = np.array([math.cos(yaw), math.sin(yaw), 0.])
    up = np.array([0., 0., 1.])
    map_from_tag = np.column_stack((np.cross(up, normal), up, normal))
    optical_from_tag = rodrigues(observation['rotation_vector_rad'])
    map_from_optical = map_from_tag @ optical_from_tag.T
    forward = map_from_optical[:, 2]
    if map_from_optical[2, 1] > -.75 or abs(forward[2]) > .5:
        raise ValueError('marker and camera orientation do not resemble an upright installation')
    center = np.array([anchor['x_m'], anchor['y_m'], 0.]) - map_from_optical @ np.asarray(
        observation['center_optical_m'], dtype=float)
    return float(center[0]), float(center[1]), math.atan2(forward[1], forward[0])


def stable_fix(observations, anchor):
    """Median pose from stationary observations of one marker, or (None, reason)."""
    if len(observations) < MIN_FIX_OBSERVATIONS:
        return None, 'too_few_observations'
    corners = np.array([o['corners_px'] for o in observations])
    if np.linalg.norm(corners - np.median(corners, axis=0), axis=2).max() > MAX_CORNER_JITTER_PX:
        return None, 'marker_moving_in_image'
    try:
        poses = np.array([camera_pose(o, anchor) for o in observations])
    except ValueError:
        return None, 'not_upright'
    x, y = np.median(poses[:, :2], axis=0)
    yaw = math.atan2(np.sin(poses[:, 2]).mean(), np.cos(poses[:, 2]).mean())
    deviation = np.arctan2(np.sin(poses[:, 2] - yaw), np.cos(poses[:, 2] - yaw))
    if (np.linalg.norm(poses[:, :2] - (x, y), axis=1).max() > MAX_FIX_SPREAD_M
            or np.abs(deviation).max() > MAX_FIX_YAW_SPREAD_RAD):
        return None, 'pose_unstable'
    rng = float(np.median([o['range_m'] for o in observations]))
    return dict(x=float(x), y=float(y), yaw=yaw, range_m=rng, samples=len(observations)), None


def free_map_cell(grid, x, y):
    origin = grid.info.origin
    q = origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    dx, dy = x - origin.position.x, y - origin.position.y
    cosine, sine = math.cos(yaw), math.sin(yaw)
    col = math.floor((cosine * dx + sine * dy) / grid.info.resolution)
    row = math.floor((-sine * dx + cosine * dy) / grid.info.resolution)
    if 0 <= col < grid.info.width and 0 <= row < grid.info.height:
        return grid.data[row * grid.info.width + col] == 0
    return False


class Explorer:
    def __init__(self, args, markers):
        import cv2
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        from std_msgs.msg import String
        from std_srvs.srv import SetBool
        from record_aruco_range_sample import marker_detector, tag_observation
        from stereo_obstacle import StereoPair

        self.cv2, self.rclpy, self.Twist = cv2, rclpy, Twist
        self.PoseWithCovarianceStamped = PoseWithCovarianceStamped
        self.tag_observation = tag_observation
        self.args, self.markers = args, markers
        self.rng = random.Random(args.seed)
        self.detect = marker_detector()
        self.node = rclpy.create_node('jetbot_explore_localize')
        self.scan = self.info = self.grid = self.amcl = self.carried = self.motor_status = None
        self.scan_received = self.frame_received = self.status_received = -math.inf
        self.last_image_stamp = 0
        self.seen = {}          # marker id -> list of observations in the current look window
        self.moving_hits = 0
        self.last_fix_at = -math.inf
        self.publisher = None
        self.enabled = False
        self.log = open(args.log, 'a') if args.log else None
        sensor = qos_profile_sensor_data
        node = self.node
        node.create_subscription(LaserScan, '/partition/wall_scan', self.on_scan, sensor)
        self.stereo = (StereoPair(node, CameraInfo, Image, sensor, args.camera_height, args.camera_pitch)
                       if args.obstacle_source == 'depth' else None)
        self.last_depth = None
        node.create_subscription(CameraInfo, '/stereo/left/camera_info', self.on_info, sensor)
        node.create_subscription(Image, '/stereo/left/image_raw', self.on_image, sensor)
        node.create_subscription(String, '/jetbot/status', self.on_status, 10)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        node.create_subscription(PoseWithCovarianceStamped, '/marker_odom/pose', self.on_carried, 10)
        node.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.initialpose = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.status_pub = node.create_publisher(String, '/explore/status', 10)
        self.enable = node.create_client(SetBool, '/jetbot/enable')
        self.SetBool = SetBool
        self.String = String

    # ---- callbacks -------------------------------------------------------
    def on_scan(self, message):
        self.scan, self.scan_received = message, monotonic()

    def on_info(self, message):
        if message.distortion_model == 'plumb_bob' and min(message.k[0], message.k[4]) > 0:
            self.info = message

    def on_map(self, message):
        if message.header.frame_id == 'map' and message.info.resolution > 0:
            self.grid = message

    @staticmethod
    def planar(message):
        p = message.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        return (p.position.x, p.position.y, yaw)

    def on_amcl(self, message):
        self.amcl = self.planar(message)

    def on_carried(self, message):
        self.carried = self.planar(message)

    def on_status(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            status = None
        self.motor_status = status if isinstance(status, dict) else None
        self.status_received = monotonic()

    def on_image(self, message):
        info = self.info
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if (info is None or stamp <= self.last_image_stamp or message.encoding not in ('bgr8', 'rgb8')
                or (message.width, message.height, message.header.frame_id)
                != (info.width, info.height, info.header.frame_id)):
            return
        if stamp - self.last_image_stamp < 100_000_000:   # ~10 Hz is enough
            return
        self.last_image_stamp = stamp
        self.frame_received = monotonic()
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        color = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
        gray = self.cv2.cvtColor(color, self.cv2.COLOR_BGR2GRAY if message.encoding == 'bgr8'
                                 else self.cv2.COLOR_RGB2GRAY)
        result = self.detect(gray)
        ids = [] if result[1] is None else [int(i) for i in result[1].ravel()]
        k, d = np.asarray(info.k).reshape(3, 3), np.asarray(info.d)
        found = False
        for marker_id in set(ids) & set(self.markers):
            obs = self.tag_observation(gray, k, marker_id, self.markers[marker_id]['side_m'],
                                       lambda _image: result, distortion=d)
            if obs is not None and obs['range_m'] <= self.args.max_marker_range:
                self.seen.setdefault(marker_id, []).append(obs)
                found = True
        self.moving_hits = self.moving_hits + 1 if found else 0

    # ---- helpers ---------------------------------------------------------
    def spin_for(self, seconds, command=None):
        end = monotonic() + seconds
        while monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=.03)
            self.check()
            if command is not None:
                self.publisher.publish(command)
                # Stop for a fresh look only once the previous fix has aged, so a
                # marker that stays in view cannot freeze the robot in place.
                if self.moving_hits >= 2 and monotonic() - self.last_fix_at > self.args.fix_cooldown:
                    return 'marker_seen'
                if command.linear.x > 0:
                    clearance = self.clearance()
                    if clearance is None or clearance <= STOP_DISTANCE_M:
                        return 'wall_close' if clearance else 'front_unknown'
        return 'done'

    def clearance(self):
        if self.stereo is not None:
            result = self.stereo.check(FORWARD_START_DISTANCE_M)
            if monotonic() - self.stereo.updated > SCAN_TIMEOUT_S:
                result = dict(state='unknown', clearance_m=None, reason='stereo_frames_stale')
            self.last_depth = result
            if result['state'] == 'clear':
                # nothing in the corridor up to the check distance
                return max(result['clearance_m'] or 0., FORWARD_START_DISTANCE_M + .01)
            if result['state'] == 'blocked':
                return result['clearance_m']
            return None
        s = self.scan
        if s is None or monotonic() - self.scan_received > SCAN_TIMEOUT_S:
            return None
        return front_clearance(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)

    def openness(self):
        if self.stereo is not None:
            return None     # no side information from the depth corridor; keep turning one way
        s = self.scan
        if s is None or monotonic() - self.scan_received > SCAN_TIMEOUT_S:
            return None
        return side_openness(s.ranges, s.angle_min, s.angle_increment, s.range_max)

    def check(self):
        now = monotonic()
        if now - self.frame_received > FRAME_TIMEOUT_S * 3:
            raise RuntimeError('camera frames stopped')
        if not self.args.execute:
            return
        if now - self.status_received > STATUS_TIMEOUT_S or not self.motor_status:
            raise RuntimeError('motor status missing or expired')
        status = self.motor_status
        if status.get('dry_run') is not False or status.get('fault') is not None:
            raise RuntimeError(f"motor status does not permit driving: {status.get('fault')}")
        expected = 1 if self.publisher is not None else 0
        if self.node.count_publishers('/cmd_vel') != expected:
            raise RuntimeError('another /cmd_vel publisher is running (close teleop first)')

    def set_enabled(self, enabled):
        if not self.enable.wait_for_service(timeout_sec=1.5):
            raise RuntimeError('motor enable service unavailable')
        future = self.enable.call_async(self.SetBool.Request(data=enabled))
        deadline = monotonic() + 1.5
        while not future.done() and monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=.03)
        if not future.done() or not future.result().success:
            raise RuntimeError('motor enable/disable request failed')
        self.enabled = enabled

    def record(self, event, **fields):
        entry = dict(time_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ'),
                     event=event, **fields)
        if self.amcl is not None and 'amcl' not in fields:
            entry['amcl'] = [round(v, 3) for v in self.amcl]
        if self.carried is not None and 'carried' not in fields:
            entry['carried'] = [round(v, 3) for v in self.carried]
        line = json.dumps(entry, ensure_ascii=False)
        print(line, flush=True)
        if self.log:
            self.log.write(line + '\n')
            self.log.flush()
        self.status_pub.publish(self.String(data=line))

    # ---- behaviour -------------------------------------------------------
    def look(self):
        """Stop, gather marker observations and publish a fix when one is stable."""
        self.seen = {}
        self.spin_for(.3, self.Twist() if self.publisher else None)   # let the image settle
        self.seen = {}
        self.spin_for(self.args.look_seconds)
        best = None
        for marker_id, observations in self.seen.items():
            fix, reason = stable_fix(observations, self.markers[marker_id])
            if fix is None:
                self.record('marker_rejected', marker_id=marker_id, reason=reason,
                            samples=len(observations))
            elif best is None or fix['range_m'] < best[1]['range_m']:
                best = (marker_id, fix)
        if best is None:
            return False
        marker_id, fix = best
        if monotonic() - self.last_fix_at < self.args.fix_cooldown:
            return True
        if self.grid is not None and not free_map_cell(self.grid, fix['x'], fix['y']):
            self.record('marker_rejected', marker_id=marker_id, reason='outside_free_map')
            return False
        before = self.amcl
        jump = None if before is None else math.hypot(fix['x'] - before[0], fix['y'] - before[1])
        carried = self.carried
        carried_jump = None if carried is None else math.hypot(fix['x'] - carried[0], fix['y'] - carried[1])
        carried_yaw = None if carried is None else math.degrees(
            math.atan2(math.sin(fix['yaw'] - carried[2]), math.cos(fix['yaw'] - carried[2])))
        self.publish_initialpose(fix)
        self.last_fix_at = monotonic()
        self.record('aruco_fix', marker_id=marker_id,
                    fix=[round(fix['x'], 3), round(fix['y'], 3), round(math.degrees(fix['yaw']), 1)],
                    range_m=round(fix['range_m'], 3), samples=fix['samples'],
                    amcl_before=None if before is None else [round(v, 3) for v in before],
                    correction_cm=None if jump is None else round(jump * 100, 1),
                    carried_before=None if carried is None else [round(v, 3) for v in carried],
                    carried_correction_cm=None if carried_jump is None else round(carried_jump * 100, 1),
                    carried_yaw_error_deg=None if carried_yaw is None else round(carried_yaw, 1))
        return True

    def publish_initialpose(self, fix):
        msg = self.PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = fix['x'], fix['y']
        msg.pose.pose.orientation.z = math.sin(fix['yaw'] / 2)
        msg.pose.pose.orientation.w = math.cos(fix['yaw'] / 2)
        cov = [0.] * 36
        std = max(.05, .05 * fix['range_m'])     # farther markers are trusted less
        cov[0] = cov[7] = std ** 2
        cov[35] = math.radians(10) ** 2
        msg.pose.covariance = cov
        self.initialpose.publish(msg)

    def step(self, previous_turn):
        clearance, openness = self.clearance(), self.openness()
        kind, direction = choose_step(clearance, openness, previous_turn, self.rng)
        depth = self.last_depth if self.stereo is not None else None
        self.record('step', kind=kind, direction=direction,
                    clearance_m=None if clearance is None else round(clearance, 2),
                    obstacle_source=self.args.obstacle_source,
                    depth=None if depth is None else {k: v for k, v in depth.items() if k != 'stamp'})
        if not self.args.execute:
            self.spin_for(.5)
            return direction
        self.moving_hits = 0
        command = self.Twist()
        if kind == 'forward':
            command.linear.x = self.args.forward_speed
            outcome = self.spin_for(self.args.forward_seconds, command)
        else:
            command.angular.z = direction * self.args.turn_speed
            outcome = self.spin_for(self.args.turn_seconds, command)
        self.publisher.publish(self.Twist())
        if outcome != 'done':
            depth = self.last_depth if self.stereo is not None else None
            self.record('step_stopped', reason=outcome,
                        depth=None if depth is None else {k: v for k, v in depth.items() if k != 'stamp'})
        return direction

    def run(self):
        start = monotonic()
        while monotonic() - start < 5 and (self.frame_received == -math.inf or self.info is None):
            self.rclpy.spin_once(self.node, timeout_sec=.1)
        if self.info is None or self.frame_received == -math.inf:
            raise RuntimeError('no left camera image; is start_reference_localization.sh running?')
        if self.args.execute:
            self.check()
            from rclpy.qos import QoSProfile
            self.publisher = self.node.create_publisher(self.Twist, '/cmd_vel', QoSProfile(depth=1))
            deadline = monotonic() + 1
            while not self.publisher.get_subscription_count() and monotonic() < deadline:
                self.rclpy.spin_once(self.node, timeout_sec=.05)
            if not self.publisher.get_subscription_count():
                raise RuntimeError('motor driver does not subscribe to /cmd_vel')
            self.set_enabled(True)
        self.record('start', execute=self.args.execute, duration_s=self.args.duration,
                    markers=sorted(self.markers))
        previous_turn = 0
        while monotonic() - start < self.args.duration:
            self.look()
            # Keep turning the same way until a forward step succeeds, so the
            # robot sweeps the room instead of wiggling in place in front of one marker.
            direction = self.step(previous_turn)
            previous_turn = direction
        self.record('finished', reason='duration')

    def stop(self):
        if self.publisher is not None:
            for _ in range(3):
                self.publisher.publish(self.Twist())
        if self.enabled:
            try:
                self.set_enabled(False)
            except RuntimeError as error:
                print(f'경고: 모터 비활성화 확인 실패 ({error}). bash jetbot_drive.sh stop을 실행하세요.')
        if self.log:
            self.log.close()
        self.node.destroy_node()


def main():
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--execute', action='store_true', help='actually enable motors and drive')
    parser.add_argument('--duration', type=float, default=120., help='total run time (s), max 600')
    parser.add_argument('--markers', type=Path,
                        default=project / 'docs/results/2026-11-25/wall-and-position-results.json',
                        help='marker survey JSON in the map frame')
    parser.add_argument('--forward-speed', type=float, default=.04, help='m/s in /cmd_vel')
    parser.add_argument('--forward-seconds', type=float, default=1.)
    parser.add_argument('--turn-speed', type=float, default=.6, help='rad/s in /cmd_vel')
    parser.add_argument('--turn-seconds', type=float, default=.5)
    parser.add_argument('--look-seconds', type=float, default=1.2)
    parser.add_argument('--fix-cooldown', type=float, default=8., help='min seconds between fixes')
    parser.add_argument('--max-marker-range', type=float, default=1.8, help='ignore farther markers (m)')
    parser.add_argument('--obstacle-source', choices=('depth', 'wall_scan'), default='depth',
                        help='depth: stereo camera corridor check (default); wall_scan: /partition/wall_scan')
    parser.add_argument('--camera-height', type=float, default=.100, help='left lens height above floor (m)')
    parser.add_argument('--camera-pitch', type=float, default=10.1,
                        help='downward camera tilt (deg), as start_reference_localization.sh assumes')
    parser.add_argument('--seed', type=int)
    parser.add_argument('--log', type=Path,
                        default=project / 'captures/explore' /
                        f"explore-{datetime.now().strftime('%Y%m%d-%H%M%S')}.jsonl")
    args = parser.parse_args()
    if not (5 <= args.duration <= 600 and 0 < args.forward_speed <= .08 and 0 < args.turn_speed <= 1.5
            and 0 < args.forward_seconds <= 2 and 0 < args.turn_seconds <= 1.5
            and .5 <= args.look_seconds <= 5 and .3 <= args.max_marker_range <= 3):
        parser.error('값이 안전 범위를 벗어났습니다. --help로 범위를 확인하세요.')
    try:
        markers = load_markers(args.markers)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(f'마커 좌표 파일 오류: {error}')
    args.log.parent.mkdir(parents=True, exist_ok=True)

    import rclpy
    rclpy.init()
    explorer = Explorer(args, markers)
    code = 0
    try:
        explorer.run()
    except KeyboardInterrupt:
        explorer.record('finished', reason='interrupted')
    except RuntimeError as error:
        explorer.record('finished', reason=str(error))
        code = 2
    finally:
        explorer.stop()
        rclpy.try_shutdown()
    print(f'기록: {args.log}')
    return code


if __name__ == '__main__':
    raise SystemExit(main())
