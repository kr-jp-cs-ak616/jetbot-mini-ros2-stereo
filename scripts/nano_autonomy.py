#!/usr/bin/env python3
"""Run ON THE NANO: slow stop-and-go driving decided on the robot itself, no PC in the loop.

The Nano looks with its own stereo camera, decides, and drives; Wi-Fi only carries a
status report out. Each step:

1. Stand still until a stereo pair taken after the robot stopped (plus --settle s) is in.
2. Check the corridor ahead (stereo_obstacle.py: SGBM depth, fitted floor, +-9 cm corridor,
   3-30 cm obstacles). 'unknown' (too little depth) counts as blocked.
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
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
from time import monotonic

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stereo_obstacle as so  # noqa: E402

SIDE_REACH_M = 1.0          # obstacle points nearer than this count for the turn side
SIDE_MIN_LATERAL_M = .09    # outside the robot corridor
SIDE_MAX_LATERAL_M = .6
GROUNDED_HEIGHT_M = .10    # an obstacle must have points this low at its depth
MIN_DEPTH_M = .38          # nearer depth is mostly false floor matches (see assess)


# ---- perception --------------------------------------------------------------------------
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
    hint = None
    if max(left, right) >= so.MIN_OBSTACLE_POINTS and abs(left - right) >= max(20, .2 * max(left, right)):
        hint = 'left' if left < right else 'right'
    result['turn_hint'] = hint
    return result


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


# ---- behaviour ---------------------------------------------------------------------------
class Policy:
    """Stop-and-go decisions. Pure logic: feed it times and observations, read commands."""

    def __init__(self, duration_s=60., forward_pulse_s=.25, turn_pulse_s=.12, settle_s=.3,
                 max_check_age_s=.5, status_timeout_s=1., image_timeout_s=3., min_battery_v=10.9,
                 max_turns_without_clear=36):
        self.duration, self.forward_pulse, self.turn_pulse = duration_s, forward_pulse_s, turn_pulse_s
        self.settle, self.max_check_age = settle_s, max_check_age_s
        self.status_timeout, self.image_timeout = status_timeout_s, image_timeout_s
        self.min_battery, self.max_turns = min_battery_v, max_turns_without_clear
        self.start = None
        self.command, self.until = 'stop', -math.inf
        self.stopped_at = -math.inf
        self.turn_dir, self.turns = 'left', 0
        self.status, self.status_time = None, -math.inf
        self.check, self.check_time = None, -math.inf
        self.image_time = -math.inf
        self.ended = None
        self.counts = dict(forward=0, left=0, right=0, blocked=0, unknown=0)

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
        if battery is not None and battery < self.min_battery:
            return self._end('battery %.2f V' % battery)
        if now - self.image_time > self.image_timeout:
            return self._end('camera_stale')
        if self.command != 'stop':
            if now < self.until:
                # A pair taken during the pulse may stop a forward move, never start one.
                if (self.command == 'forward' and self.check_time > self.until - self.forward_pulse
                        and self.check and self.check['state'] == 'blocked'):
                    self.command, self.stopped_at = 'stop', now
                    return 'stop', 'blocked_while_moving'
                return self.command, 'pulse'
            self.command, self.stopped_at = 'stop', now
            return 'stop', 'pulse_done'
        fresh = (self.check is not None and self.check_time >= self.stopped_at + self.settle
                 and now - self.check_time <= self.max_check_age)
        if not fresh:
            return 'stop', 'waiting_for_view'
        state = self.check['state']
        if state == 'clear':
            self.turns = 0
            self.counts['forward'] += 1
            return self._pulse('forward', self.forward_pulse, now, 'clear')
        self.counts['blocked' if state == 'blocked' else 'unknown'] += 1
        if self.turns >= self.max_turns:
            return self._end('no_clear_way')
        if self.turns == 0 and self.check.get('turn_hint'):
            self.turn_dir = self.check['turn_hint']
        self.turns += 1
        self.counts[self.turn_dir] += 1
        return self._pulse(self.turn_dir, self.turn_pulse, now, state)

    def _pulse(self, command, seconds, now, reason):
        self.command, self.until = command, now + seconds
        self.check = None
        return command, reason


def twist_values(command, linear=.04, angular=.5):
    """(linear.x, angular.z) for a command; same magnitudes the PC wall visits used."""
    return {'forward': (linear, 0.), 'left': (0., angular), 'right': (0., -angular)}.get(command, (0., 0.))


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
    checker = so.StereoObstacle(geometry, args.camera_height, args.camera_pitch)
    times, states = [], {}
    for path in lefts[:args.replay_limit]:
        right_path = next(iter(right_dir.glob(path.stem + '.*')), None)
        if right_path is None:
            continue
        left, right = (cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in (path, right_path))
        t0 = monotonic()
        disparity = checker.disparity(left, right)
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
    parser.add_argument('--turn-pulse', type=float, default=.12, help='s per turn pulse (~10 deg)')
    parser.add_argument('--settle', type=float, default=.3)
    parser.add_argument('--min-battery', type=float, default=10.9)
    parser.add_argument('--camera-height', type=float, default=.094)
    parser.add_argument('--camera-pitch', type=float, default=so.DEFAULT_PITCH_DEG)
    parser.add_argument('--raw', action='store_true', help='use image_raw instead of the JPEG /compressed topics')
    parser.add_argument('--replay', type=Path, help='exported stereo frames folder (no ROS, no motors)')
    parser.add_argument('--replay-limit', type=int, default=1000)
    parser.add_argument('--log', type=Path, default=Path.home() / 'nano_autonomy_logs' /
                        ('autonomy-%s.jsonl' % datetime.now().strftime('%Y%m%d-%H%M%S')))
    args = parser.parse_args()
    if args.replay:
        return replay(args.replay, args)

    import cv2
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    policy = Policy(args.duration, args.forward_pulse, args.turn_pulse, args.settle, min_battery_v=args.min_battery)
    rclpy.init()
    node = rclpy.create_node('nano_autonomy')
    cmd_pub = node.create_publisher(Twist, '/cmd_vel', 1)
    status_pub = node.create_publisher(String, '/nano/autonomy_status', 10)
    enable = node.create_client(SetBool, '/jetbot/enable')
    args.log.parent.mkdir(parents=True, exist_ok=True)
    log = open(str(args.log), 'a')
    s = dict(infos={}, frames={}, rectifier=None, checker=None, geometry=None, pose=None, last=None,
             check_ms=[], decision=None)

    def record(event, **fields):
        line = json.dumps(dict(time_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ'),
                               event=event, **fields), ensure_ascii=False)
        log.write(line + '\n')
        log.flush()
        print(line, flush=True)

    def on_info(side, message):
        if side not in s['infos']:
            s['infos'][side] = dict(k=list(message.k), d=list(message.d), r=list(message.r), p=list(message.p),
                                    size=(message.width, message.height))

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
        s['frames'][side] = (stamp, monotonic(), message)
        policy.on_image(monotonic())

    def on_status(message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if isinstance(report, dict):
            policy.on_status(report, monotonic())

    def on_pose(message):
        try:
            s['pose'] = json.loads(message.data)
        except ValueError:
            pass

    def run_check():
        """Corridor check on the newest synchronized pair not checked yet."""
        if {'left', 'right'} - set(s['frames']) or {'left', 'right'} - set(s['infos']):
            return
        (tl, ml, left), (tr, mr, right) = s['frames']['left'], s['frames']['right']
        if abs(tl - tr) > .04 or s['last'] == (tl, tr):
            return
        s['last'] = (tl, tr)
        if s['rectifier'] is None:
            size = s['infos']['left']['size']
            s['rectifier'] = Rectifier(cv2, s['infos'], size)
            s['geometry'] = so.stereo_geometry(s['infos']['left']['p'], s['infos']['right']['p'], np.eye(3).ravel())
            s['checker'] = so.StereoObstacle(s['geometry'], args.camera_height, args.camera_pitch)
        t0 = monotonic()
        gray = [s['rectifier'](side, to_gray(m)) for side, m in (('left', left), ('right', right))]
        disparity = s['checker'].disparity(gray[0], gray[1])
        xyz, _, _ = so.points_from_disparity(disparity, s['geometry'])
        result = assess(xyz, args.camera_height, s['geometry']['baseline'] / 2, args.check_distance,
                        args.camera_pitch)
        s['check_ms'].append((monotonic() - t0) * 1000)
        del s['check_ms'][:-50]
        # Capture time on this clock: arrival of the later frame of the pair.
        policy.on_check(result, min(ml, mr))
        s['result'] = result

    def call_enable(value):
        if not enable.wait_for_service(timeout_sec=3):
            raise RuntimeError('no /jetbot/enable service')
        future = enable.call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if value and not (future.done() and future.result().success):
            raise RuntimeError('enable failed')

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

    record('start', execute=args.execute, duration_s=args.duration, check_distance_m=args.check_distance)
    reason, last_report = 'not_started', 0.
    enabled = False
    try:
        end = monotonic() + 8
        while monotonic() < end and (policy.status is None or len(s['frames']) < 2):
            rclpy.spin_once(node, timeout_sec=.05)
        if policy.status is None:
            raise RuntimeError('no /jetbot/status')
        if args.execute:
            if policy.status.get('enabled'):
                raise RuntimeError('motors already enabled by something else')
            call_enable(True)
            enabled = True
        policy.begin(monotonic())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.01)
            if policy.command == 'stop' or policy.command == 'forward':
                run_check()
            command, reason = policy.step(monotonic())
            if args.execute:
                twist = Twist()
                twist.linear.x, twist.angular.z = twist_values(command)
                cmd_pub.publish(twist)
            if (command, reason) != s['decision'] and reason not in ('pulse', 'waiting_for_view'):
                result = s.get('result') or {}
                record('decision', command=command, reason=reason, corridor=result.get('state'),
                       clearance_m=result.get('clearance_m'), turn_hint=result.get('turn_hint'),
                       pose=s['pose'], battery_v=(policy.status or {}).get('battery_voltage'))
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
    except KeyboardInterrupt:
        reason = 'interrupted'
    except Exception as error:
        reason = 'error %s' % error
    finally:
        try:
            cmd_pub.publish(Twist())
            if enabled:
                call_enable(False)
        except Exception as error:     # context already shut down by a signal
            reason += ' (stop: %s)' % error
        ms = s['check_ms']
        record('stop', reason=reason, counts=policy.counts,
               check_ms_median=round(float(np.median(ms))) if ms else None)
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
