#!/usr/bin/env python3
"""Room map, markers and the planned route for rviz2 (read only: publishes views, never commands).

Topics, all in frame 'map':
  /room/map      nav_msgs/OccupancyGrid   map2_room (maps/map2-room-reference-20261118), latched
  /room/markers  visualization_msgs/MarkerArray  surveyed walls (room_walls.json), ArUco
                 markers 22-25 with their facing arrows, the goal viewpoint
  /room/plan     nav_msgs/Path            GoalPlanner route from /nano/pose_json to the goal, 1 Hz
The nano itself publishes /nano/pose (PoseWithCovarianceStamped, frame map).
Started by rviz_room.sh with config/rviz/nano_room.rviz.
"""

import argparse
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'src/jetbot_stereo')]
import nano_autonomy as na  # noqa: E402


def load_grid(yaml_path):
    """(width, height, resolution, origin_xy, data[-1..100]) from a map_server yaml + pgm."""
    import cv2
    import yaml
    meta = yaml.safe_load(Path(yaml_path).read_text())
    image = cv2.imread(str(Path(yaml_path).parent / meta['image']), cv2.IMREAD_GRAYSCALE)
    occupied = 255 * (1 - meta.get('occupied_thresh', .65))
    free = 255 * (1 - meta.get('free_thresh', .196))
    rows = image[::-1]                     # OccupancyGrid row 0 is the bottom (origin) row
    data = [100 if v <= occupied else 0 if v >= free else -1 for v in rows.ravel().tolist()]
    return image.shape[1], image.shape[0], float(meta['resolution']), meta['origin'][:2], data


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--room', type=Path, default=HERE.parent / 'docker/nano_autonomy/room_walls.json')
    ap.add_argument('--map-yaml', type=Path,
                    default=HERE.parent / 'maps/map2-room-reference-20261118/map2_room.yaml')
    ap.add_argument('--goal-marker', type=int, default=23)
    a = ap.parse_args()

    import rclpy
    from geometry_msgs.msg import Point, PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path as PathMsg
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import ColorRGBA, String
    from visualization_msgs.msg import Marker, MarkerArray

    data = json.loads(a.room.read_text())
    walls = na.load_room(a.room)
    markers = data['markers']
    planner = na.GoalPlanner(walls, markers[str(a.goal_marker)]) if str(a.goal_marker) in markers else None

    rclpy.init()
    node = rclpy.create_node('rviz_room_publisher')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub = node.create_publisher(OccupancyGrid, '/room/map', latched)
    marker_pub = node.create_publisher(MarkerArray, '/room/markers', latched)
    plan_pub = node.create_publisher(PathMsg, '/room/plan', 10)
    s = dict(pose=None)
    node.create_subscription(String, '/nano/pose_json', lambda m: s.update(pose=json.loads(m.data)), 10)

    def stamp(header):
        header.frame_id = 'map'
        header.stamp = node.get_clock().now().to_msg()

    grid = OccupancyGrid()
    stamp(grid.header)
    w, h, res, origin, cells = load_grid(a.map_yaml)
    grid.info.width, grid.info.height, grid.info.resolution = w, h, res
    grid.info.origin.position.x, grid.info.origin.position.y = float(origin[0]), float(origin[1])
    grid.info.origin.orientation.w = 1.
    grid.data = cells

    def color(r, g, b, alpha=1.):
        return ColorRGBA(r=r, g=g, b=b, a=alpha)

    items = MarkerArray()
    lines = Marker(ns='walls', id=0, type=Marker.LINE_LIST, action=Marker.ADD)
    stamp(lines.header)
    lines.scale.x, lines.color, lines.pose.orientation.w = .03, color(.13, .16, .19), 1.
    for (x0, y0), (x1, y1) in walls:
        lines.points += [Point(x=float(x0), y=float(y0), z=.05), Point(x=float(x1), y=float(y1), z=.05)]
    items.markers.append(lines)
    for i, (mid, mk) in enumerate(sorted(markers.items())):
        yaw = math.radians(mk['normal_yaw_deg'])
        arrow = Marker(ns='aruco', id=i, type=Marker.ARROW, action=Marker.ADD)
        stamp(arrow.header)
        arrow.points = [Point(x=mk['x_m'], y=mk['y_m'], z=.1),
                        Point(x=mk['x_m'] + .2 * math.cos(yaw), y=mk['y_m'] + .2 * math.sin(yaw), z=.1)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .03, .06, .06
        arrow.color, arrow.pose.orientation.w = color(.17, .5, .72), 1.
        label = Marker(ns='aruco_label', id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text='ArUco ' + mid)
        stamp(label.header)
        label.pose.position.x, label.pose.position.y, label.pose.position.z = mk['x_m'], mk['y_m'] - .12, .2
        label.pose.orientation.w, label.scale.z, label.color = 1., .1, color(.17, .5, .72)
        items.markers += [arrow, label]
    if planner is not None:
        goal = Marker(ns='goal', id=0, type=Marker.SPHERE, action=Marker.ADD)
        stamp(goal.header)
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = planner.goal[0], planner.goal[1], .05
        goal.pose.orientation.w = 1.
        goal.scale.x = goal.scale.y = goal.scale.z = .08
        goal.color = color(.84, .19, .12)
        items.markers.append(goal)

    def publish_static():
        stamp(grid.header)
        map_pub.publish(grid)
        for item in items.markers:
            stamp(item.header)
        marker_pub.publish(items)

    def publish_plan():
        p = s['pose']
        if planner is None or not p or 'x_m' not in p:
            return
        route, _ = planner.plan((p['x_m'], p['y_m']))
        msg = PathMsg()
        stamp(msg.header)
        for x, y in route:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.orientation.w = float(x), float(y), 1.
            msg.poses.append(pose)
        plan_pub.publish(msg)

    publish_static()
    node.create_timer(5., publish_static)
    node.create_timer(1., publish_plan)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
