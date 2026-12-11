#!/usr/bin/env python3
"""Reset the AMCL pose automatically whenever a surveyed ArUco marker is seen.

Runs next to start_reference_localization.sh and never drives: drive with
teleop or explore_localize.py as usual. The left camera is watched
continuously; when one surveyed marker has been seen steadily (robot and
marker still in the image) for --window seconds, its map pose is sent to
/initialpose. Between markers AMCL keeps whatever it has (wall scan or
odometry only); the marker is the authority whenever it is visible.

A fix is not re-sent for the same place: after a publish the next one needs
--min-interval seconds and a correction of at least --min-correction m or
--min-yaw-correction degrees against the current /amcl_pose.
"""

import argparse
from collections import deque
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
from time import monotonic

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from explore_localize import free_map_cell, load_markers, stable_fix  # noqa: E402


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class FixGate:
    """Decide whether a stable marker fix should reset AMCL."""

    def __init__(self, min_interval=3., min_correction=.03, min_yaw_correction_deg=3.):
        self.min_interval = min_interval
        self.min_correction = min_correction
        self.min_yaw = math.radians(min_yaw_correction_deg)
        self.last_publish = -math.inf

    def decide(self, fix, amcl, now):
        """Return ('publish' | 'recent' | 'agrees', correction_m, yaw_correction_rad)."""
        correction = yaw_correction = None
        if amcl is not None:
            correction = math.hypot(fix['x'] - amcl[0], fix['y'] - amcl[1])
            yaw_correction = angle_difference(fix['yaw'], amcl[2])
        if now - self.last_publish < self.min_interval:
            return 'recent', correction, yaw_correction
        if (correction is not None and correction < self.min_correction
                and abs(yaw_correction) < self.min_yaw):
            return 'agrees', correction, yaw_correction
        self.last_publish = now
        return 'publish', correction, yaw_correction


def best_fix(windows, markers):
    """Closest stable fix among markers seen in the window: (marker_id, fix) or (None, reasons)."""
    best, reasons = None, {}
    for marker_id, observations in windows.items():
        fix, reason = stable_fix([o for _, o in observations], markers[marker_id])
        if fix is None:
            reasons[marker_id] = reason
        elif best is None or fix['range_m'] < best[1]['range_m']:
            best = (marker_id, fix)
    return (best, None) if best else (None, reasons)


class Relocalizer:
    def __init__(self, args, markers):
        import cv2
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
        from record_aruco_range_sample import marker_detector, tag_observation

        self.cv2, self.rclpy, self.String = cv2, rclpy, String
        self.Pose = PoseWithCovarianceStamped
        self.tag_observation, self.detect = tag_observation, marker_detector()
        self.args, self.markers = args, markers
        self.gate = FixGate(args.min_interval, args.min_correction, args.min_yaw_correction)
        self.windows = {}            # marker id -> deque of (monotonic time, observation)
        self.info = self.grid = self.amcl = None
        self.last_stamp = 0
        self.last_reject = {}
        self.log = open(args.log, 'a') if args.log else None
        node = self.node = rclpy.create_node('jetbot_marker_relocalize')
        sensor = qos_profile_sensor_data
        node.create_subscription(CameraInfo, '/stereo/left/camera_info', self.on_info, sensor)
        node.create_subscription(Image, '/stereo/left/image_raw', self.on_image, sensor)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        node.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.status = node.create_publisher(String, '/marker_relocalize/status', 10)
        node.create_timer(.2, self.evaluate)

    def on_info(self, message):
        if message.distortion_model == 'plumb_bob' and min(message.k[0], message.k[4]) > 0:
            self.info = message

    def on_map(self, message):
        if message.header.frame_id == 'map' and message.info.resolution > 0:
            self.grid = message

    def on_amcl(self, message):
        p = message.pose.pose
        q = p.orientation
        self.amcl = (p.position.x, p.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def on_image(self, message):
        info = self.info
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if (info is None or stamp - self.last_stamp < 100_000_000 or message.encoding not in ('bgr8', 'rgb8')
                or (message.width, message.height) != (info.width, info.height)):
            return
        self.last_stamp = stamp
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        color = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
        gray = self.cv2.cvtColor(color, self.cv2.COLOR_BGR2GRAY if message.encoding == 'bgr8'
                                 else self.cv2.COLOR_RGB2GRAY)
        result = self.detect(gray)
        ids = set() if result[1] is None else {int(i) for i in result[1].ravel()}
        k, d = np.asarray(info.k).reshape(3, 3), np.asarray(info.d)
        now = monotonic()
        for marker_id in ids & set(self.markers):
            obs = self.tag_observation(gray, k, marker_id, self.markers[marker_id]['side_m'],
                                       lambda _image: result, distortion=d)
            if obs is not None and obs['range_m'] <= self.args.max_marker_range:
                self.windows.setdefault(marker_id, deque()).append((now, obs))

    def evaluate(self):
        now = monotonic()
        for marker_id in list(self.windows):
            window = self.windows[marker_id]
            while window and now - window[0][0] > self.args.window:
                window.popleft()
            if not window:
                del self.windows[marker_id]
        if not self.windows:
            return
        best, reasons = best_fix(self.windows, self.markers)
        if best is None:
            for marker_id, reason in reasons.items():
                if reason != 'too_few_observations' and self.last_reject.get(marker_id) != reason:
                    self.record('marker_rejected', marker_id=marker_id, reason=reason)
                self.last_reject[marker_id] = reason
            return
        marker_id, fix = best
        self.last_reject.pop(marker_id, None)
        if self.grid is not None and not free_map_cell(self.grid, fix['x'], fix['y']):
            self.record('marker_rejected', marker_id=marker_id, reason='outside_free_map')
            self.windows.pop(marker_id, None)
            return
        decision, correction, yaw_correction = self.gate.decide(fix, self.amcl, now)
        if decision == 'recent':
            return
        fields = dict(marker_id=marker_id,
                      fix=[round(fix['x'], 3), round(fix['y'], 3), round(math.degrees(fix['yaw']), 1)],
                      range_m=round(fix['range_m'], 3), samples=fix['samples'],
                      amcl_before=None if self.amcl is None else
                      [round(self.amcl[0], 3), round(self.amcl[1], 3), round(math.degrees(self.amcl[2]), 1)],
                      correction_cm=None if correction is None else round(correction * 100, 1),
                      yaw_correction_deg=None if yaw_correction is None else
                      round(math.degrees(yaw_correction), 1))
        self.windows.pop(marker_id, None)       # need a fresh window for the next decision
        if decision == 'agrees':
            self.gate.last_publish = now        # also rate-limit repeated "agrees" lines
            self.record('amcl_agrees', **fields)
            return
        self.publish(fix)
        self.record('initialpose_sent', **fields)

    def publish(self, fix):
        msg = self.Pose()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = fix['x'], fix['y']
        msg.pose.pose.orientation.z = math.sin(fix['yaw'] / 2)
        msg.pose.pose.orientation.w = math.cos(fix['yaw'] / 2)
        cov = [0.] * 36
        std = max(.05, .05 * fix['range_m'])     # farther markers are trusted less
        cov[0] = cov[7] = std ** 2
        cov[35] = math.radians(5) ** 2
        msg.pose.covariance = cov
        self.publisher.publish(msg)
        # AMCL publishes /amcl_pose only after the robot moves; until then the
        # pose just sent is the best estimate, so a still robot is not reset again.
        self.amcl = (fix['x'], fix['y'], fix['yaw'])

    def record(self, event, **fields):
        line = json.dumps(dict(time_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ'),
                               event=event, **fields), ensure_ascii=False)
        print(line, flush=True)
        if self.log:
            self.log.write(line + '\n')
            self.log.flush()
        self.status.publish(self.String(data=line))

    def close(self):
        if self.log:
            self.log.close()
        self.node.destroy_node()


def main():
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--markers', type=Path, default=project / 'docs/markers/map2-markers.json',
                        help='marker survey JSON in the map frame')
    parser.add_argument('--window', type=float, default=1., help='seconds of steady view needed for a fix')
    parser.add_argument('--max-marker-range', type=float, default=1.8, help='ignore farther markers (m)')
    parser.add_argument('--min-interval', type=float, default=3., help='min seconds between resets')
    parser.add_argument('--min-correction', type=float, default=.03,
                        help='skip the reset when AMCL is already this close (m) ...')
    parser.add_argument('--min-yaw-correction', type=float, default=3.,
                        help='... and within this many degrees')
    parser.add_argument('--log', type=Path,
                        default=project / 'captures/relocalize' /
                        f"relocalize-{datetime.now().strftime('%Y%m%d-%H%M%S')}.jsonl")
    args = parser.parse_args()
    if not (.5 <= args.window <= 5 and .3 <= args.max_marker_range <= 3 and args.min_interval >= .5):
        parser.error('값이 안전 범위를 벗어났습니다. --help로 범위를 확인하세요.')
    try:
        markers = load_markers(args.markers)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(f'마커 좌표 파일 오류: {error}')
    args.log.parent.mkdir(parents=True, exist_ok=True)

    import rclpy
    rclpy.init()
    relocalizer = Relocalizer(args, markers)
    relocalizer.record('start', markers=sorted(markers))
    try:
        rclpy.spin(relocalizer.node)
    except KeyboardInterrupt:
        pass
    finally:
        relocalizer.close()
        rclpy.try_shutdown()
    print(f'기록: {args.log}')


if __name__ == '__main__':
    main()
