#!/usr/bin/env python3
"""Build the surveyed walls as fixed 3D panels and pin them into the live RTAB-Map map.

The walls are not taken from what the camera happens to detect: they come from
the reference map (map2_room occupancy grid, every occupied cell) and the
tape-surveyed wall segments, extruded from the panel base to the panel top
(0.005-0.2045 m). They are published once, latched, as a PointCloud2 on
/fixed_walls in the frame `reference_map`.

RTAB-Map's own `map` frame starts wherever mapping started, so a surveyed
marker ties the two together: when one is seen steadily, its pose in the
reference map (as in marker_relocalize.py) and the camera pose in RTAB-Map's
`map` (from TF) give the transform map -> reference_map, which is broadcast
as TF. In rviz (Fixed Frame: map) the RTAB-Map cloud and the fixed walls then
overlap; where the cloud bends away from a panel, the map has drifted.

Runs next to start_mapping.sh; never drives.
"""

import argparse
from collections import deque
import math
from pathlib import Path
import sys
from time import monotonic

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from explore_localize import load_markers  # noqa: E402
from marker_relocalize import best_fix  # noqa: E402

PANEL_BASE_M = .005
PANEL_TOP_M = .2045


def occupied_cells(image, resolution, origin, occupied_thresh=.65, negate=False):
    """Map XY of occupied cell centres of a ROS map_server image (row 0 = top)."""
    pixels = np.asarray(image, dtype=float)
    occupancy = pixels / 255. if negate else (255. - pixels) / 255.
    rows, cols = np.nonzero(occupancy > occupied_thresh)
    height = pixels.shape[0]
    x = origin[0] + (cols + .5) * resolution
    y = origin[1] + (height - rows - .5) * resolution
    yaw = origin[2] if len(origin) > 2 else 0.
    if yaw:
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = origin[0] + c * (x - origin[0]) - s * (y - origin[1]), origin[1] + s * (x - origin[0]) + c * (y - origin[1])
    return np.column_stack((x, y))


def segment_xy(segments, step=.02):
    points = []
    for (x0, y0), (x1, y1) in segments:
        n = max(2, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)) + 1)
        t = np.linspace(0., 1., n)
        points.append(np.column_stack((x0 + t * (x1 - x0), y0 + t * (y1 - y0))))
    return np.vstack(points) if points else np.empty((0, 2))


def extrude(xy, base=PANEL_BASE_M, top=PANEL_TOP_M, step=.02):
    """Stack each wall XY from base to top: (N*levels, 3) float32."""
    levels = np.append(np.arange(base, top, step), top)
    xy = np.asarray(xy, dtype=float)
    out = np.empty((len(xy) * len(levels), 3), np.float32)
    out[:, :2] = np.repeat(xy, len(levels), axis=0)
    out[:, 2] = np.tile(levels, len(xy))
    return out


def compose(a, b):
    """Planar pose a ∘ b (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def map_from_reference(camera_in_map, camera_in_reference):
    """Transform reference_map -> RTAB-Map map from one camera pose seen in both frames."""
    return compose(camera_in_map, inverse(camera_in_reference))


def median_transform(transforms):
    t = np.asarray(transforms, dtype=float)
    yaw = math.atan2(np.sin(t[:, 2]).mean(), np.cos(t[:, 2]).mean())
    return float(np.median(t[:, 0])), float(np.median(t[:, 1])), yaw


def load_walls(args):
    parts = []
    if args.reference_map and args.reference_map.exists():
        import cv2
        import yaml
        meta = yaml.safe_load(args.reference_map.read_text())
        image = cv2.imread(str(args.reference_map.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"cannot read {meta['image']}")
        parts.append(occupied_cells(image, float(meta['resolution']), meta['origin'],
                                    float(meta.get('occupied_thresh', .65)), bool(meta.get('negate', 0))))
    if args.survey and args.survey.exists():
        import json
        parts.append(segment_xy(json.loads(args.survey.read_text()).get('walls_xy_m', [])))
    if not parts or not sum(len(p) for p in parts):
        raise ValueError('no wall cells found (check --reference-map / --survey)')
    return extrude(np.vstack(parts), step=args.height_step)


class FixedWalls:
    def __init__(self, args, markers, points):
        import cv2
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, PointCloud2
        from sensor_msgs_py import point_cloud2
        from std_msgs.msg import Header
        import tf2_ros
        from record_aruco_range_sample import marker_detector, tag_observation

        self.cv2, self.rclpy, self.tf2_ros = cv2, rclpy, tf2_ros
        self.TransformStamped = TransformStamped
        self.tag_observation, self.detect = tag_observation, marker_detector()
        self.args, self.markers = args, markers
        self.node = node = rclpy.create_node('jetbot_fixed_walls')
        self.info = None
        self.last_stamp = 0
        self.windows = {}
        self.transforms = deque(maxlen=args.keep_fixes)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, node)
        self.broadcaster = tf2_ros.TransformBroadcaster(node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pub = node.create_publisher(PointCloud2, '/fixed_walls', latched)
        header = Header(frame_id='reference_map')
        self.cloud = point_cloud2.create_cloud_xyz32(header, points.tolist())
        self.cloud_pub.publish(self.cloud)
        sensor = qos_profile_sensor_data
        node.create_subscription(CameraInfo, '/stereo/left/camera_info', self.on_info, sensor)
        node.create_subscription(Image, '/stereo/left/image_raw', self.on_image, sensor)
        node.create_timer(.2, self.evaluate)
        node.create_timer(.1, self.broadcast)
        node.get_logger().info(f'{len(points)} fixed wall points on /fixed_walls (frame reference_map)')

    def on_info(self, message):
        if message.distortion_model == 'plumb_bob' and min(message.k[0], message.k[4]) > 0:
            self.info = message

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
        if not ids & set(self.markers):
            return
        try:
            tf = self.buffer.lookup_transform(self.args.map_frame, self.args.camera_frame, message.header.stamp,
                                              timeout=self.rclpy.duration.Duration(seconds=.05))
        except (self.tf2_ros.LookupException, self.tf2_ros.ExtrapolationException,
                self.tf2_ros.ConnectivityException):
            return
        t, q = tf.transform.translation, tf.transform.rotation
        # yaw of the camera link's x axis (forward) in the RTAB-Map map
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        camera_in_map = (t.x, t.y, yaw)
        k, d = np.asarray(info.k).reshape(3, 3), np.asarray(info.d)
        now = monotonic()
        for marker_id in ids & set(self.markers):
            obs = self.tag_observation(gray, k, marker_id, self.markers[marker_id]['side_m'],
                                       lambda _image: result, distortion=d)
            if obs is not None and obs['range_m'] <= self.args.max_marker_range:
                obs['camera_in_map'] = camera_in_map
                self.windows.setdefault(marker_id, deque()).append((now, obs))

    def evaluate(self):
        now = monotonic()
        for marker_id in list(self.windows):
            window = self.windows[marker_id]
            while window and now - window[0][0] > 1.:
                window.popleft()
            if not window:
                del self.windows[marker_id]
        if not self.windows:
            return
        best, _ = best_fix(self.windows, self.markers)
        if best is None:
            return
        marker_id, fix = best
        observations = [o for _, o in self.windows.pop(marker_id)]
        poses = np.array([o['camera_in_map'] for o in observations])
        camera_in_map = (float(np.median(poses[:, 0])), float(np.median(poses[:, 1])),
                         math.atan2(np.sin(poses[:, 2]).mean(), np.cos(poses[:, 2]).mean()))
        transform = map_from_reference(camera_in_map, (fix['x'], fix['y'], fix['yaw']))
        self.transforms.append(transform)
        x, y, yaw = median_transform(self.transforms)
        self.node.get_logger().info(
            f'marker {marker_id} at {fix["range_m"]:.2f} m -> map->reference_map '
            f'({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f}°) from {len(self.transforms)} fix(es)')

    def broadcast(self):
        if not self.transforms:
            return
        x, y, yaw = median_transform(self.transforms)
        msg = self.TransformStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.args.map_frame
        msg.child_frame_id = 'reference_map'
        msg.transform.translation.x, msg.transform.translation.y = x, y
        msg.transform.rotation.z, msg.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.broadcaster.sendTransform(msg)


def main():
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--reference-map', type=Path,
                        default=project / 'maps/map2-room-reference-20261118/map2_room.yaml',
                        help='map_server YAML of the reference room (occupied cells become walls)')
    parser.add_argument('--survey', type=Path,
                        default=project / 'docs/results/2026-11-25/wall-and-position-results.json',
                        help='JSON with tape-surveyed walls_xy_m segments')
    parser.add_argument('--markers', type=Path, default=project / 'docs/markers/map2-markers.json')
    parser.add_argument('--map-frame', default='map', help="RTAB-Map's map frame")
    parser.add_argument('--camera-frame', default='stereo_camera_link')
    parser.add_argument('--height-step', type=float, default=.02)
    parser.add_argument('--max-marker-range', type=float, default=1.8)
    parser.add_argument('--keep-fixes', type=int, default=5, help='median over the last N marker fixes')
    parser.add_argument('--save-ply', type=Path, help='also write the fixed walls as an ASCII PLY and exit')
    args = parser.parse_args()
    try:
        points = load_walls(args)
        markers = load_markers(args.markers)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    if args.save_ply:
        header = ('ply\nformat ascii 1.0\nelement vertex %d\nproperty float x\nproperty float y\n'
                  'property float z\nend_header\n' % len(points))
        args.save_ply.write_text(header + '\n'.join('%.4f %.4f %.4f' % tuple(p) for p in points) + '\n')
        print(f'{len(points)} points -> {args.save_ply}')
        return
    import rclpy
    rclpy.init()
    walls = FixedWalls(args, markers, points)
    try:
        rclpy.spin(walls.node)
    except KeyboardInterrupt:
        pass
    finally:
        walls.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
