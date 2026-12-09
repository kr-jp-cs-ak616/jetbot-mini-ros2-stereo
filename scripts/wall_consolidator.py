#!/usr/bin/env python3
"""Confirm detected walls once, without duplicates, and keep them fixed in the map.

RTAB-Map stores a wall scan per node, so the same panel seen from many nodes is
drawn many times and moves whenever the graph is corrected. This node keeps one
wall map instead:

* Each /partition/wall_scan beam is placed in the `map` frame (the reference
  map, corrected by the ArUco markers through marker_relocalize.py / AMCL) and
  counted in a --resolution grid cell, once per scan.
* Only scans taken shortly after a marker fix (--marker-window seconds, from
  /marker_relocalize/status) are counted, so walls are recorded only while the
  position is marker-confirmed.
* A cell seen in --min-hits scans becomes a confirmed wall and is frozen: it is
  never moved or removed afterwards.
* A new cell within --merge-radius of a confirmed wall belongs to that wall and
  is ignored, so a panel seen again a few cm off does not become a second wall.
* With the room map (--reference-map) only detections within
  --max-reference-distance of one of its walls count, so a wall that is not in
  the room (e.g. a false diagonal) is never fixed; --load drops such cells too.

Confirmed walls are published latched on /confirmed_walls (PointCloud2, panels
0.005-0.2045 m high, frame map) and saved to --save, which --load reads back so
the fixed walls carry over to the next session. Never drives.
"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
from time import monotonic

import numpy as np

PANEL_BASE_M = .005
PANEL_TOP_M = .2045


def beams_in_map(ranges, angle_min, angle_increment, range_min, range_max, pose, max_range=None):
    """Valid beam end points as map XY, given the scan frame's planar map pose (x, y, yaw)."""
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    if max_range is not None:
        valid &= ranges <= max_range
    r, a = ranges[valid], angles[valid] + pose[2]
    return np.column_stack((pose[0] + r * np.cos(a), pose[1] + r * np.sin(a)))


class WallCells:
    def __init__(self, resolution=.02, min_hits=5, merge_radius=.06, reference_xy=None, max_reference_distance=.15):
        self.resolution, self.min_hits, self.merge_radius = resolution, min_hits, merge_radius
        self.hits = {}
        self.confirmed = set()
        self._reach = int(math.ceil(merge_radius / resolution))
        # Allowed cells: within max_reference_distance of a wall in the given room map (None = anywhere)
        self.allowed = None
        if reference_xy is not None and len(reference_xy):
            r = int(math.ceil(max_reference_distance / resolution))
            limit = (max_reference_distance / resolution) ** 2
            offsets = [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1) if dx * dx + dy * dy <= limit]
            base = {self.key(x, y) for x, y in reference_xy}
            self.allowed = {(c[0] + dx, c[1] + dy) for c in base for dx, dy in offsets}

    def prune_outside_reference(self):
        """Drop fixed cells that are not near any wall of the room map; return how many."""
        if self.allowed is None:
            return 0
        outside = {c for c in self.confirmed if c not in self.allowed}
        self.confirmed -= outside
        return len(outside)

    def key(self, x, y):
        return int(round(x / self.resolution)), int(round(y / self.resolution))

    def near_confirmed(self, cell):
        r = self._reach
        limit = (self.merge_radius / self.resolution) ** 2
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                if dx * dx + dy * dy <= limit and (cell[0] + dx, cell[1] + dy) in self.confirmed:
                    return True
        return False

    def add_scan(self, points_xy):
        """Count each cell once per scan; return the cells confirmed by this scan."""
        cells = {self.key(x, y) for x, y in points_xy}
        if self.allowed is not None:
            cells &= self.allowed
        new = []
        for cell in cells:
            if cell in self.confirmed or self.near_confirmed(cell):
                continue
            self.hits[cell] = self.hits.get(cell, 0) + 1
            if self.hits[cell] >= self.min_hits:
                new.append(cell)
        # confirm the strongest first so a neighbour in the same scan merges into it
        for cell in sorted(new, key=lambda c: -self.hits[c]):
            if not self.near_confirmed(cell):
                self.confirmed.add(cell)
                self.hits.pop(cell, None)
        return [c for c in new if c in self.confirmed]

    def xy(self):
        return np.array(sorted(self.confirmed), dtype=float).reshape(-1, 2) * self.resolution

    def serialize(self):
        return dict(frame_id='map', resolution_m=self.resolution, min_hits=self.min_hits,
                    merge_radius_m=self.merge_radius, panel_base_m=PANEL_BASE_M, panel_top_m=PANEL_TOP_M,
                    confirmed_cells=sorted([list(c) for c in self.confirmed]))

    def load(self, data):
        if data.get('frame_id') != 'map' or abs(float(data['resolution_m']) - self.resolution) > 1e-9:
            raise ValueError('saved walls use another frame or resolution')
        self.confirmed.update(tuple(c) for c in data['confirmed_cells'])


def extrude(xy, base=PANEL_BASE_M, top=PANEL_TOP_M, step=.02):
    levels = np.append(np.arange(base, top, step), top)
    out = np.empty((len(xy) * len(levels), 3), np.float32)
    out[:, :2] = np.repeat(np.asarray(xy, dtype=float), len(levels), axis=0)
    out[:, 2] = np.tile(levels, len(xy))
    return out


NANO_FIX_MAX_AGE_S = 2.     # since_marker_s of a /nano/pose_json report
NANO_FIX_MAX_STD_M = .10


def nano_fix_confirms(report):
    """True when a /nano/pose_json report is a fresh marker fix of the nano's own localizer.

    The nano locates itself from the same surveyed markers (map frame), so a fresh fix
    confirms the map position as well as the laptop's marker relocalizer does; while the
    robot turns the laptop often has no steady marker view (2026-12-09 15:52: all 12 wall
    scans of a run held for want of a laptop confirmation).
    """
    if not isinstance(report, dict) or 'x_m' not in report:
        return False
    age = report.get('since_marker_s')
    return (age is not None and age <= NANO_FIX_MAX_AGE_S
            and report.get('std_m', 1.) <= NANO_FIX_MAX_STD_M)


def main():
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--scan', default='/partition/wall_scan')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--resolution', type=float, default=.02)
    parser.add_argument('--min-hits', type=int, default=5, help='scans that must see a cell before it is fixed')
    parser.add_argument('--merge-radius', type=float, default=.06,
                        help='cells this close to a fixed wall are the same wall (m)')
    parser.add_argument('--max-range', type=float, default=1.25)
    parser.add_argument('--marker-window', type=float, default=60.,
                        help='count scans only this many seconds after a marker fix; 0 = always')
    parser.add_argument('--reference-map', type=Path,
                        default=project / 'maps/map2-room-reference-20261118/map2_room.yaml',
                        help='room map YAML; only detections near its walls are fixed (missing file = no filter)')
    parser.add_argument('--reference-mesh', type=Path, default=None,
                        help='3d-marker room model (scripts/room_reference.py MESH by default when it exists); '
                             'used instead of --reference-map; "none" = use --reference-map')
    parser.add_argument('--max-reference-distance', type=float, default=.15,
                        help='max distance from a room-map wall for a detection to count (m)')
    parser.add_argument('--load', type=Path, help='fixed walls from an earlier session')
    parser.add_argument('--save', type=Path,
                        default=project / 'maps' / f"confirmed-walls-{datetime.now().strftime('%Y%m%d-%H%M%S')}.json")
    args = parser.parse_args()
    if not (.005 <= args.resolution <= .1 and args.min_hits >= 2 and 0 <= args.merge_radius <= .3):
        parser.error('값이 범위를 벗어났습니다.')
    reference_xy = None
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import room_reference
    mesh = room_reference.MESH if args.reference_mesh is None else args.reference_mesh
    if str(mesh) != 'none' and Path(mesh).exists():
        # The 3d-marker model is the most accurate room reference (markers lie on its panels within 2 mm).
        reference_xy = room_reference.reference_points(
            room_reference.wall_segments(room_reference.read_mesh_vertices(mesh)), step=args.resolution / 2)
        print(f'3d-marker 벽 {len(reference_xy)}점 기준, {args.max_reference_distance:.2f} m 안의 감지만 확정')
    elif args.reference_map and args.reference_map.exists():
        import cv2
        import yaml
        from fixed_walls import occupied_cells
        meta = yaml.safe_load(args.reference_map.read_text())
        image = cv2.imread(str(args.reference_map.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
        reference_xy = occupied_cells(image, float(meta['resolution']), meta['origin'],
                                      float(meta.get('occupied_thresh', .65)), bool(meta.get('negate', 0)))
        print(f'방 지도 벽 {len(reference_xy)}칸 기준, {args.max_reference_distance:.2f} m 안의 감지만 확정')
    walls = WallCells(args.resolution, args.min_hits, args.merge_radius, reference_xy, args.max_reference_distance)
    if args.load:
        walls.load(json.loads(args.load.read_text()))
        removed = walls.prune_outside_reference()
        if removed:
            print(f'불러온 벽 중 방 지도 벽에서 먼 {removed}칸을 지웠습니다')

    import rclpy
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header, String
    import tf2_ros

    rclpy.init()
    node = rclpy.create_node('jetbot_wall_consolidator')
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)
    publisher = node.create_publisher(PointCloud2, '/confirmed_walls',
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    state = dict(last_fix=-math.inf, used=0, skipped_no_marker=0, skipped_tf=0, dirty=True)

    def publish():
        cloud = point_cloud2.create_cloud_xyz32(Header(frame_id=args.map_frame,
                                                       stamp=node.get_clock().now().to_msg()),
                                                extrude(walls.xy()).tolist())
        publisher.publish(cloud)
        args.save.parent.mkdir(parents=True, exist_ok=True)
        args.save.write_text(json.dumps(walls.serialize()))
        state['dirty'] = False

    def on_status(message):
        try:
            event = json.loads(message.data).get('event')
        except (ValueError, AttributeError):
            return
        if event in ('initialpose_sent', 'amcl_agrees'):
            state['last_fix'] = monotonic()

    def on_scan(scan):
        if args.marker_window and monotonic() - state['last_fix'] > args.marker_window:
            state['skipped_no_marker'] += 1
            return
        try:
            tf = buffer.lookup_transform(args.map_frame, scan.header.frame_id, scan.header.stamp,
                                         timeout=Duration(seconds=.1))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            state['skipped_tf'] += 1
            return
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        points = beams_in_map(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                              scan.range_max, (t.x, t.y, yaw), args.max_range)
        if not len(points):
            return
        state['used'] += 1
        if walls.add_scan(points):
            state['dirty'] = True

    def report():
        if state['dirty']:
            publish()
        node.get_logger().info(
            f"고정된 벽 칸 {len(walls.confirmed)}개 (후보 {len(walls.hits)}), 사용한 스캔 {state['used']}, "
            f"마커 확인 없어 건너뜀 {state['skipped_no_marker']}, TF 없음 {state['skipped_tf']}, "
            f"nano 마커 확인 {state.get('nano_fixes', 0)}")

    node.create_subscription(LaserScan, args.scan, on_scan, qos_profile_sensor_data)
    node.create_subscription(String, '/marker_relocalize/status', on_status, 10)
    # scripts/nano_pose_reseed.py: the nano's marker pose re-seeds the laptop after lost tracking.
    node.create_subscription(String, '/nano_pose_reseed/status', on_status, 10)

    def on_nano_pose(message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if nano_fix_confirms(report):
            state['last_fix'] = monotonic()
            state['nano_fixes'] = state.get('nano_fixes', 0) + 1

    # scripts/nano_localizer.py on the nano: its own marker fixes confirm too.
    node.create_subscription(String, '/nano/pose_json', on_nano_pose, 10)
    node.create_timer(2., report)
    publish()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        args.save.write_text(json.dumps(walls.serialize()))
        print(f'고정된 벽: {args.save} ({len(walls.confirmed)}칸)')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
