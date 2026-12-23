#!/usr/bin/env python3
"""Laptop bridge: the fire-inspection web server (team_project3, robot-service) <-> the nano.

The server talks to each robot through rosbridge (WebSocket JSON) and web_video_server
(HTTP JPEG). Nothing extra is installed for that: this file serves both itself, with the
standard library, and relays to the nano's ROS 2 topics (ROS_DOMAIN_ID 16) through rclpy.

  ws://<laptop>:9090   rosbridge v2 subset: advertise / subscribe (throttle_rate) / unsubscribe /
                       publish / call_service /rosapi/topics. Any ROS topic and type is relayed.
  http://<laptop>:8081 /snapshot?topic=..  and  /stream?topic=..  (JPEG / MJPEG from the nano's
                       compressed left camera)

Contract topics it makes (docs/design/INTERFACES.md of team_project3, 2.1 / 2.3), all in the
SERVER's map frame (--transform maps nano map -> server map):
  /inspection/map_pose     geometry_msgs/PoseStamped 5 Hz   rotation centre (wheel axle), not the lens
  /odom                    nav_msgs/Odometry 5 Hz          same pose (the server's "connected" check)
  /battery_state           sensor_msgs/BatteryState 1 Hz  from /jetbot/status
  /inspection/bridge_status String 1 Hz  {"navReady", "localized", "poseQuality"}
  /inspection/goal         <- {"goalId", "x", "y", "yaw"}  runs ./nano_drive.sh go x:y on the nano
                              (dry, motors off, unless --execute)
  /inspection/goal_cancel  <- {"goalId"} | "*"              ./nano_drive.sh stop
  /inspection/goal_status  -> {"goalId", "state", "code", "reason", "traveled", "arrivalError"}
  /patrol/align            <- {"cmdId", "kind", "markerId"}  START: is the pose from a fresh marker fix?
  /patrol/align_status     -> {"cmdId", "state", "code", "reason", "error"}

  python3 scripts/nano_patrol_bridge.py [--execute] [--transform config/server_map_transform.json]

Register the nano in the web admin (로봇 등록) with config like
  {"kind": "PATROL", "rosbridgeUrl": "ws://<laptop>:9090", "videoUrl": "http://<laptop>:8081",
   "topics": {"image": "/stereo/left/image_raw", "camera": "/stereo/left/camera_info"}}
"""

import argparse
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import re
import socket
import struct
import subprocess
import threading
import time

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
FIX_FRESH_S = 5.          # align START: a marker fix this recent counts as aligned
LOCALIZED_MAX_STD_M = .15


# ---- pure helpers (tested without ROS) ---------------------------------------------------
class MapTransform:
    """server = R(yaw) * nano + (x, y); yaw_server = yaw_nano + yaw."""

    def __init__(self, x=0., y=0., yaw_deg=0.):
        self.x, self.y, self.yaw = float(x), float(y), math.radians(float(yaw_deg))

    @classmethod
    def load(cls, path):
        if path is None or not Path(path).exists():
            return cls()
        d = json.loads(Path(path).read_text())
        return cls(d.get('x', 0.), d.get('y', 0.), d.get('yaw_deg', 0.))

    def to_server(self, x, y, yaw=0.):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y, wrap(yaw + self.yaw)

    def to_nano(self, x, y, yaw=0.):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy, wrap(yaw - self.yaw)


AVOID_FRESH_S = 5.    # marks/route from the last check: checks come every ~1-3 s while driving


INITIAL_POSE_FILE = PROJECT / 'captures' / 'initial_pose.json'   # web start pose for the next home run



# The nano for the peer's Nav2 obstacle layer: its body as points in the map frame (2026-12-22).
# The nano sits below the TurtleBot's lidar, so the lidar never marks it; these points do.
PEER_CLOUD_TOPIC = '/peer_cloud'
PEER_CLOUD_Z_M = .1


def body_points(x, y, radius_m):
    """A filled disc of points: the center, a ring at half radius and a ring at the edge."""
    pts = [(x, y)]
    for r, n in ((radius_m * .5, 6), (radius_m, 12)):
        pts += [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    return pts


def peer_cloud_msg(points, stamp_s, frame='map', z=PEER_CLOUD_Z_M):
    """A rosbridge JSON sensor_msgs/PointCloud2 (x, y, z float32) of map-frame points."""
    data = b''.join(struct.pack('<fff', px, py, z) for px, py in points)
    sec = int(stamp_s)
    return dict(header=dict(stamp=dict(sec=sec, nanosec=int((stamp_s - sec) * 1e9)), frame_id=frame),
                height=1, width=len(points), is_bigendian=False, point_step=12, row_step=12 * len(points),
                is_dense=True, data=base64.b64encode(data).decode(),
                fields=[dict(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate('xyz')])

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


STOP_CODES = {
    'goal_reached': ('SUCCEEDED', ''),
    'goal_skipped_timeout': ('ABORTED', 'NO_PROGRESS'),
    'time_limit': ('ABORTED', 'NO_PROGRESS'),
    'no_clear_way': ('ABORTED', 'BLOCKED_NO_PATH'),
    'goal_turns_exhausted': ('ABORTED', 'NAV_FAILED'),
    'contacts': ('ABORTED', 'NAV_FAILED'),
    'interrupted': ('CANCELED', ''),
}


DRIVE_RESUMES = 2       # a run that died on an error (check_error, no stop line) is started again


def drive_crashed(reason):
    """nano_autonomy ended on an error rather than on the goal: no stop line, or check_error."""
    return reason is None or reason.startswith('check_error')


def stop_status(reason, dry):
    """(state, code) for nano_autonomy's stop reason."""
    if dry:
        return 'ABORTED', 'DRY_RUN'
    for key, value in STOP_CODES.items():
        if reason.startswith(key):
            return value
    if reason.startswith('battery'):
        return 'ABORTED', 'BATTERY_LOW'
    return 'ABORTED', 'NAV_FAILED'


def parse_drive_line(line):
    """nano_drive.sh output -> ('stop', reason) | ('pose', (x, y)) | None."""
    m = re.match(r"^\d\d:\d\d:\d\d stop \{'reason': '([^']*)'", line)
    if m:
        return 'stop', m.group(1)
    m = re.search(r'위치: (-?[\d.]+) (-?[\d.]+) ', line)
    if m:
        return 'pose', (float(m.group(1)), float(m.group(2)))
    return None


def bridge_status(pose, status_age_s, now_age_s=0.):
    """The contract's bridge status from the nano's pose report."""
    nav = status_age_s is not None and status_age_s < 3.
    std = (pose or {}).get('std_m')
    localized = bool(pose and pose.get('x_m') is not None and std is not None and std <= LOCALIZED_MAX_STD_M
                     and now_age_s < 2.)
    return {'navReady': nav, 'localized': localized, 'poseQuality': None if std is None else round(std, 3)}


def align_result(kind, pose):
    """(state, code, reason, error) for /patrol/align with the nano's current pose."""
    if kind != 'START':
        return 'ABORTED', 'UNSUPPORTED', '%s 정렬은 아직 없음' % kind, None
    p = pose or {}
    since = p.get('since_marker_s')
    if p.get('source') == 'marker' or (since is not None and since <= FIX_FRESH_S):
        return 'SUCCEEDED', '', '', {'xy': 0., 'yaw': 0.}
    return 'ABORTED', 'MARKER_NOT_FOUND', '최근 %s초 안에 본 마커가 없음' % FIX_FRESH_S, None


TELEOP_HOLD_S = .35        # no key message this long: stop (the web repeats every 100 ms)
TELEOP_RELEASE_S = 5.      # idle this long: motors off, /cmd_vel publisher removed
TELEOP_LINEAR, TELEOP_ANGULAR = .04, .5   # the nano's drive magnitudes (nano_autonomy twist_values)


def teleop_command(linear, angular):
    """Web arrow keys (0.18 m/s, 0.9 rad/s) -> the nano's fixed forward and turn commands."""
    lin = math.copysign(TELEOP_LINEAR, linear) if abs(linear) > 1e-3 else 0.
    ang = math.copysign(TELEOP_ANGULAR, angular) if abs(angular) > 1e-3 else 0.
    return lin, ang


# ---- WebSocket (RFC 6455, server side, text frames) ----------------------------------------
def ws_accept_key(key):
    return base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()


def ws_frame(text):
    data = text.encode()
    n = len(data)
    if n < 126:
        head = struct.pack('!BB', 0x81, n)
    elif n < 65536:
        head = struct.pack('!BBH', 0x81, 126, n)
    else:
        head = struct.pack('!BBQ', 0x81, 127, n)
    return head + data


def ws_read_frame(read):
    """(opcode, payload bytes) from read(n) (blocking), client frames are masked."""
    b0, b1 = read(2)
    opcode, masked, n = b0 & 0x0F, b1 & 0x80, b1 & 0x7F
    if n == 126:
        n = struct.unpack('!H', read(2))[0]
    elif n == 127:
        n = struct.unpack('!Q', read(8))[0]
    mask = read(4) if masked else b'\0\0\0\0'
    payload = bytearray(read(n))
    for i in range(n):
        payload[i] ^= mask[i % 4]
    return opcode, bytes(payload), bool(b0 & 0x80)


def to_json_value(value):
    """rosbridge JSON for a converted message value (uint8[] as base64, like rosbridge)."""
    if isinstance(value, (bytes, bytearray)):
        return base64.b64encode(bytes(value)).decode()
    if isinstance(value, dict):
        return {k: to_json_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_json_value(v) for v in value]
    if hasattr(value, 'tolist'):
        return value.tolist()
    if hasattr(value, 'typecode'):          # array.array
        return base64.b64encode(value.tobytes()).decode() if value.typecode == 'B' else list(value)
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


# ---- peer robot (TurtleBot) over its rosbridge -------------------------------------------------
PEER_RADIUS_M = .22      # TurtleBot3 Waffle Pi: Nav2 robot_radius
PEER_FRESH_S = 2.        # pose older than this: the peer is not shown to the nano
PEER_GRID_M = .05        # its lidar points thinned to this grid
PEER_REACH_M = 3.        # ... and to this far from the nano
NANO_RADIUS_M = .125     # sent to the peer: the nano's footprint


def ws_client_connect(host, port, timeout=5.):
    """A websocket client socket (handshake done)."""
    import socket
    sock = socket.create_connection((host, port), timeout=timeout)
    key = base64.b64encode(os.urandom(16)).decode()
    sock.sendall(('GET / HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                  'Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n' % (host, port, key)).encode())
    head = b''
    while b'\r\n\r\n' not in head:
        chunk = sock.recv(1)
        if not chunk:
            raise ConnectionError('closed during handshake')
        head += chunk
    if b' 101 ' not in head.split(b'\r\n', 1)[0]:
        raise ConnectionError(head.split(b'\r\n', 1)[0].decode(errors='replace'))
    sock.settimeout(None)
    return sock


def ws_client_frame(text):
    """A masked text frame (client to server)."""
    data = text.encode()
    mask = os.urandom(4)
    n = len(data)
    head = bytes([0x81]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + struct.pack('>H', n)
                            if n < 65536 else bytes([0x80 | 127]) + struct.pack('>Q', n))
    return head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data))


PEER_ROUTE_STEP_M = .1   # its planned route thinned to this spacing
PEER_ROUTE_MAX_S = 180.  # a route older than this is dropped
PEER_ROUTE_DONE_M = .3   # ... and when the peer is this near its end
DODGE_MARGIN_M = .12     # the nano stands idle on the peer's route: move this far clear of its body
DODGE_RADII_M = (.3, .45, .6, .8, 1.)   # spots tried around the nano, nearest first,
DODGE_STEP_DEG = 30      # ... every this many degrees
DODGE_VIEW_M, DODGE_VIEW_DEG = 1.5, 40.   # not in front of the peer at its goal (its camera view)
DODGE_AGAIN_S = 15.      # after a dodge drive, not again this soon
DODGE_POSE_STD_M = .15   # only on a pose this good (a marker fix not long ago)


def remaining_route(route, pose):
    """The part of a route (map x, y list) from the point nearest pose on, thinned to
    PEER_ROUTE_STEP_M; [] once pose is within PEER_ROUTE_DONE_M of its end."""
    if len(route) < 2 or pose is None:
        return []
    if math.hypot(route[-1][0] - pose[0], route[-1][1] - pose[1]) <= PEER_ROUTE_DONE_M:
        return []
    # Theta* (the TurtleBot's planner) gives few vertices joined by long straight legs:
    # fill the legs in at PEER_ROUTE_STEP_M first, then cut at the point nearest pose.
    dense = [tuple(route[0])]
    for a, b in zip(route, route[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / PEER_ROUTE_STEP_M))
        dense += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    i = min(range(len(dense)), key=lambda k: math.hypot(dense[k][0] - pose[0], dense[k][1] - pose[1]))
    out = [dense[i]]
    for q in dense[i + 1:]:
        if math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) >= PEER_ROUTE_STEP_M - 1e-9:
            out.append(q)
    if out[-1] != dense[-1]:
        out.append(dense[-1])
    return [[round(x, 3), round(y, 3)] for x, y in out]


def dodge_spot(planner, nano_xy, route, peer_xy, clear_m=PEER_RADIUS_M + NANO_RADIUS_M + DODGE_MARGIN_M,
               end_yaw=None):
    """Where the idle nano should go so the peer's remaining route (map x, y list, from the
    peer on) passes clear of it: None when it already does or no spot is free. Spots around
    the nano, nearest first, off the map's walls, reached straight, clear of the route, the
    peer and the route's end (where the peer will stand), and with end_yaw (its arrival
    heading) not in front of it there: that is the marker it came to photograph."""
    if not route or min(math.hypot(q[0] - nano_xy[0], q[1] - nano_xy[1]) for q in route) >= clear_m:
        return None
    end = route[-1]
    for r in DODGE_RADII_M:
        for k in range(0, 360, DODGE_STEP_DEG):
            x = nano_xy[0] + r * math.cos(math.radians(k))
            y = nano_xy[1] + r * math.sin(math.radians(k))
            if planner.blocked[planner.cell(x, y)] or not planner.line_clear(nano_xy, (x, y)):
                continue
            if min(math.hypot(q[0] - x, q[1] - y) for q in route) < clear_m + .05:
                continue
            if math.hypot(peer_xy[0] - x, peer_xy[1] - y) < clear_m or math.hypot(end[0] - x, end[1] - y) < clear_m + .1:
                continue
            if end_yaw is not None and math.hypot(x - end[0], y - end[1]) < DODGE_VIEW_M:
                off = math.atan2(y - end[1], x - end[0]) - end_yaw
                if abs(math.degrees(math.atan2(math.sin(off), math.cos(off)))) < DODGE_VIEW_DEG:
                    continue
            return (round(x, 3), round(y, 3))
    return None


def peer_message(peer_pose, peer_pts, nano_xy, name='waffle-pi', route=()):
    """What the nano gets about the peer: its footprint and its lidar points near the nano
    (thinned; none on the nano itself, which a lidar at nano height would see)."""
    robots = [dict(name=name, x=round(peer_pose[0], 3), y=round(peer_pose[1], 3),
                   yaw_deg=round(math.degrees(peer_pose[2]), 1), radius_m=PEER_RADIUS_M)]
    cells = set()
    for x, y in peer_pts:
        if nano_xy is not None:
            d = math.hypot(x - nano_xy[0], y - nano_xy[1])
            if d > PEER_REACH_M or d < NANO_RADIUS_M + .1:
                continue
        cells.add((round(x / PEER_GRID_M), round(y / PEER_GRID_M)))
    return dict(robots=robots, pts=[[round(cx * PEER_GRID_M, 3), round(cy * PEER_GRID_M, 3)] for cx, cy in sorted(cells)],
                route=remaining_route(list(route), peer_pose))


# ---- the bridge -----------------------------------------------------------------------------

def nano_stop(node):
    """nano_drive.sh stop; on a slow link (2026-12-17 16:1x: 1-3 s ping) it can outlast the
    timeout, which used to raise in the callback and kill the bridge."""
    try:
        subprocess.run([str(PROJECT / 'nano_drive.sh'), 'stop'], cwd=str(PROJECT), timeout=30)
    except (subprocess.TimeoutExpired, OSError) as error:
        node.get_logger().warn('nano stop: %r' % error)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=9090)
    ap.add_argument('--video-port', type=int, default=8081)
    ap.add_argument('--execute', action='store_true', help='drive (motors on); default: dry runs only')
    ap.add_argument('--no-teleop', action='store_true', help='ignore the web arrow keys (/cmd_vel_teleop)')
    ap.add_argument('--transform', default=str(PROJECT / 'config/server_map_transform.json'),
                    help='nano map -> server map: {"x", "y", "yaw_deg"} (missing file: identity)')
    ap.add_argument('--image-topic', default='/stereo/left/image_raw/compressed')
    ap.add_argument('--map-yaml', default=str(PROJECT / 'maps/old_map-20261214/old_map.yaml'),
                    help='nano map sent as /inspection/map every 5 s (the server draws it); "" = none')
    ap.add_argument('--room', default=str(PROJECT / 'docker/nano_autonomy/room_walls_old_map.json'),
                    help="the nano's map walls (for where to step aside from the peer's route)")
    ap.add_argument('--no-dodge', action='store_true', help='do not move the idle nano off the peer route')
    ap.add_argument('--peer', default='',
                    help='peer robot rosbridge host:port (TurtleBot, same map): its pose and lidar go to the '
                         'nano as /nano/peer_json, the nano footprint and marks to it as /inspection/peer_obstacles')
    a = ap.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.set_message import set_message_fields
    from rosidl_runtime_py.utilities import get_message
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, CompressedImage
    from std_msgs.msg import String
    import nano_autonomy as na

    tf = MapTransform.load(a.transform)
    rclpy.init()
    node = rclpy.create_node('nano_patrol_bridge')
    s = dict(pose=None, pose_t=None, status=None, status_t=None, jpeg=None, goal=None)
    lock = threading.Lock()
    clients = []                                      # Client objects

    # -- ROS side: relay any topic for the websocket clients
    ros_pubs, ros_subs = {}, {}

    def ros_publisher(topic, type_name):
        if topic not in ros_pubs:
            ros_pubs[topic] = node.create_publisher(get_message(type_name), topic, 10)
        return ros_pubs[topic]

    def ros_subscribe(topic, type_name):
        if topic in ros_subs:
            return
        cls = get_message(type_name)

        def on_msg(msg, topic=topic):
            payload = to_json_value(message_to_ordereddict(msg))
            for c in list(clients):
                c.deliver(topic, payload)
        qos = qos_profile_sensor_data if 'Image' in type_name or 'CameraInfo' in type_name else 10
        ros_subs[topic] = node.create_subscription(cls, topic, on_msg, qos)

    local = {}                                        # topics this bridge itself answers

    def publish_local(topic, payload):
        for c in list(clients):
            c.deliver(topic, payload)

    # -- contract outputs
    pose_pub = node.create_publisher(PoseStamped, '/inspection/map_pose', 10)
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    battery_pub = node.create_publisher(BatteryState, '/battery_state', 10)
    bridge_pub = node.create_publisher(String, '/inspection/bridge_status', 10)
    goal_status_pub = node.create_publisher(String, '/inspection/goal_status', 10)
    align_status_pub = node.create_publisher(String, '/patrol/align_status', 10)
    for topic in ('/inspection/map_pose', '/odom', '/battery_state', '/inspection/bridge_status',
                  '/inspection/goal_status', '/patrol/align_status'):
        local[topic] = True

    # -- the web's '초기 위치 지정' (click + drag heading) on the home map: the nano has no
    # marker there, so it goes to the localizer as a replacing seed and is kept in
    # INITIAL_POSE_FILE, which nano_drive.sh uses once as the next run's start (--pose-hint).
    home_map = 'home_room' in (a.map_yaml or '')
    seed_pub = node.create_publisher(String, '/nano/seed_pose', 10)

    def seed_from_web(msg):
        pp = msg.pose.pose
        yaw = 2 * math.atan2(pp.orientation.z, pp.orientation.w)
        x, y, yaw = tf.to_nano(pp.position.x, pp.position.y, yaw)
        pose = dict(x_m=round(x, 3), y_m=round(y, 3), yaw_deg=round(math.degrees(yaw), 1))
        INITIAL_POSE_FILE.parent.mkdir(parents=True, exist_ok=True)
        INITIAL_POSE_FILE.write_text(json.dumps(dict(pose, time=time.time())))
        data = String(data=json.dumps(dict(pose, replace=True)))
        for i in range(3):                    # single messages were lost (2026-12-16)
            threading.Timer(.4 * i, seed_pub.publish, args=(data,)).start()
        node.get_logger().info('초기 위치 (웹): %s' % pose)

    def emit(pub, topic, msg):
        pub.publish(msg)
        publish_local(topic, to_json_value(message_to_ordereddict(msg)))

    def server_pose():
        p = s['pose']
        if not p or p.get('x_m') is None:
            return None
        ax, ay, yaw = na.axle_pose((p['x_m'], p['y_m'], math.radians(p['yaw_deg'])))
        return tf.to_server(ax, ay, yaw)

    def on_pose(msg):
        try:
            s['pose'], s['pose_t'] = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def on_status(msg):
        try:
            s['status'], s['status_t'] = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def on_image(msg):
        s['jpeg'] = bytes(msg.data)

    def on_avoid(msg):
        try:
            s['avoid'], s['avoid_t'] = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    node.create_subscription(String, '/nano/avoid_json', on_avoid, 10)
    node.create_subscription(String, '/nano/pose_json', on_pose, 10)
    node.create_subscription(String, '/jetbot/status', on_status, 10)
    node.create_subscription(CompressedImage, a.image_topic, on_image, qos_profile_sensor_data)

    def tick_fast():
        q = server_pose()
        if q is None:
            return
        stamp = node.get_clock().now().to_msg()
        ps = PoseStamped()
        ps.header.frame_id, ps.header.stamp = 'map', stamp
        ps.pose.position.x, ps.pose.position.y = q[0], q[1]
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(q[2] / 2), math.cos(q[2] / 2)
        emit(pose_pub, '/inspection/map_pose', ps)
        od = Odometry()
        od.header = ps.header
        od.child_frame_id = 'base_link'
        od.pose.pose = ps.pose
        emit(odom_pub, '/odom', od)

    def tick_slow():
        now = time.monotonic()
        age = None if s['status_t'] is None else now - s['status_t']
        pose_age = 1e9 if s['pose_t'] is None else now - s['pose_t']
        emit(bridge_pub, '/inspection/bridge_status',
             String(data=json.dumps(bridge_status(s['pose'], age, pose_age))))
        st = s['status'] or {}
        if st.get('battery_voltage') is not None:
            b = BatteryState()
            b.voltage = float(st['battery_voltage'])
            b.percentage = float(min(1., max(0., (b.voltage - 10.5) / (12.4 - 10.5))))   # 3S pack, rough
            b.present = True
            emit(battery_pub, '/battery_state', b)

    # -- obstacle marks and the route for the web map: '/inspection/scan_map' (drawn like lidar
    # points, kept 1.5 s by the server) and '/plan' (nav_msgs/Path, kept 3 s)
    local['/inspection/scan_map'] = local['/plan'] = True

    def tick_avoid():
        av, t = s.get('avoid'), s.get('avoid_t')
        if not av or t is None or time.monotonic() - t > AVOID_FRESH_S:
            return
        pts = [list(tf.to_server(x, y)[:2]) for x, y in av.get('marks', [])]
        if pts:
            publish_local('/inspection/scan_map', dict(data=json.dumps(dict(pts=[[round(x, 3), round(y, 3)] for x, y in pts]))))
        route = [tf.to_server(x, y)[:2] for x, y in av.get('route', [])]
        if len(route) >= 2:
            publish_local('/plan', dict(header=dict(frame_id='map'), poses=[
                dict(pose=dict(position=dict(x=round(x, 3), y=round(y, 3), z=0.))) for x, y in route]))

    node.create_timer(.5, tick_avoid)

    # -- peer robot: read its map pose and lidar (map frame), send ours
    peer_pub = node.create_publisher(String, '/nano/peer_json', 10)
    peer = dict(pose=None, pose_t=None, pts=[], sock=None, route=[], route_t=None, goal=None)

    def peer_loop(host, port):
        while True:
            try:
                sock = ws_client_connect(host, port)
                for topic, typ in (('/inspection/map_pose', 'geometry_msgs/msg/PoseStamped'),
                                   ('/inspection/scan_map', 'std_msgs/msg/String'),
                                   ('/plan', 'nav_msgs/msg/Path'),
                                   ('/inspection/goal', 'std_msgs/msg/String'),
                                   ('/inspection/goal_status', 'std_msgs/msg/String')):
                    sock.sendall(ws_client_frame(json.dumps(dict(op='subscribe', topic=topic, type=typ))))
                sock.sendall(ws_client_frame(json.dumps(dict(op='advertise', topic='/inspection/peer_obstacles',
                                                             type='std_msgs/msg/String'))))
                sock.sendall(ws_client_frame(json.dumps(dict(op='advertise', topic=PEER_CLOUD_TOPIC,
                                                             type='sensor_msgs/msg/PointCloud2'))))
                peer['sock'] = sock
                node.get_logger().info('peer connected %s:%d' % (host, port))
                read = sock.makefile('rb')
                while True:
                    op, payload, _ = ws_read_frame(read.read)
                    if op == 8:
                        raise ConnectionError('peer closed')
                    if op != 1:
                        continue
                    m = json.loads(payload)
                    if m.get('op') != 'publish':
                        continue
                    if m['topic'] == '/inspection/map_pose':
                        q = m['msg']['pose']
                        o = q['orientation']
                        yaw = 2 * math.atan2(o['z'], o['w'])
                        x, y, yaw = tf.to_nano(q['position']['x'], q['position']['y'], yaw)
                        peer['pose'], peer['pose_t'] = (x, y, yaw), time.monotonic()
                    elif m['topic'] == '/inspection/scan_map':
                        pts = json.loads(m['msg']['data']).get('pts', [])
                        peer['pts'] = [tf.to_nano(px, py)[:2] for px, py in pts]
                    elif m['topic'] == '/plan':
                        # Nav2 plans once per goal (and on replans): keep it until done
                        peer['route'] = [tf.to_nano(q['pose']['position']['x'], q['pose']['position']['y'])[:2]
                                         for q in m['msg'].get('poses', [])]
                        peer['route_t'] = time.monotonic()
                    elif m['topic'] == '/inspection/goal':
                        try:
                            g = json.loads(m['msg']['data'])
                            yaw = g.get('yaw')
                            yaw = float(yaw) if yaw is not None and math.isfinite(float(yaw)) else None
                            gx, gy, gyaw = tf.to_nano(float(g['x']), float(g['y']), yaw or 0.)
                            peer['goal'], peer['goal_yaw'] = (gx, gy), (None if yaw is None else gyaw)
                        except (ValueError, KeyError, TypeError):
                            pass
                    elif m['topic'] == '/inspection/goal_status':
                        st = json.loads(m['msg']['data']).get('state', '')
                        if st in ('SUCCEEDED', 'FAILED', 'CANCELED', 'CANCELLED', 'ABORTED', 'REJECTED'):
                            peer['route'], peer['goal'] = [], None
            except Exception as error:
                peer['sock'] = None
                node.get_logger().warning('peer %s:%d: %s (retry in 5 s)' % (host, port, error))
                time.sleep(5)

    def tick_peer():
        now = time.monotonic()
        p = s['pose'] or {}
        nano = (p['x_m'], p['y_m']) if p.get('x_m') is not None else None
        if peer['route_t'] is not None and now - peer['route_t'] > PEER_ROUTE_MAX_S:
            peer['route'] = []
        if peer['pose'] is not None and now - peer['pose_t'] <= PEER_FRESH_S:
            peer_pub.publish(String(data=json.dumps(peer_message(peer['pose'], peer['pts'], nano,
                                                                 route=peer['route']))))
            maybe_dodge(p, now)
        sock = peer['sock']
        if sock is not None and nano is not None:
            ax, ay, ayaw = na.axle_pose((p['x_m'], p['y_m'], math.radians(p['yaw_deg'])))
            sx, sy, syaw = tf.to_server(ax, ay, ayaw)
            av = s.get('avoid') if s.get('avoid_t') and now - s['avoid_t'] <= AVOID_FRESH_S else None
            marks = [list(tf.to_server(x, y)[:2]) for x, y in (av or {}).get('marks', [])]
            body = dict(robots=[dict(name='jetbot-nano', x=round(sx, 3), y=round(sy, 3),
                                     yaw_deg=round(math.degrees(syaw), 1), radius_m=NANO_RADIUS_M)],
                        pts=[[round(x, 3), round(y, 3)] for x, y in marks],
                        route=[list(tf.to_server(x, y)[:2]) for x, y in (av or {}).get('route', [])])
            cloud = peer_cloud_msg(body_points(sx, sy, NANO_RADIUS_M) + [tuple(q) for q in marks], time.time())
            try:
                sock.sendall(ws_client_frame(json.dumps(dict(op='publish', topic='/inspection/peer_obstacles',
                                                             msg=dict(data=json.dumps(body))))))
                sock.sendall(ws_client_frame(json.dumps(dict(op='publish', topic=PEER_CLOUD_TOPIC, msg=cloud))))
            except OSError:
                pass

    dodge = dict(planner=None, until=-1e9, paused=False)   # paused: the web's stop, until its next goal

    def maybe_dodge(p, now):
        """The TurtleBot's route runs over the idle nano: drive it to a spot clear of the route."""
        if a.no_dodge or not a.execute or dodge['paused'] or now < dodge['until']:
            return
        route = remaining_route(list(peer['route']), peer['pose'])
        pg = peer.get('goal')
        if pg is not None and math.hypot(pg[0] - peer['pose'][0], pg[1] - peer['pose'][1]) <= PEER_ROUTE_DONE_M:
            pg = peer['goal'] = None         # it is there
        if pg is not None and not route:
            # Nav2 does not plan into the nano standing on its goal (the nano is on its costmap):
            # the goal itself is what has to be cleared.
            route = [pg]
        if not route:
            return
        if p.get('x_m') is None or p.get('std_m', 1.) > DODGE_POSE_STD_M or now - (s['pose_t'] or -1e9) > 2.:
            return
        with lock:
            if s['goal'] is not None:
                return                       # driving: nano_autonomy yields by itself
        if dodge['planner'] is None:
            dodge['planner'] = na.GoalPlanner(na.load_room(Path(a.room)), point=(0., 0.))
        ax, ay, _ = na.axle_pose((p['x_m'], p['y_m'], math.radians(p['yaw_deg'])))
        spot = dodge_spot(dodge['planner'], (ax, ay), route, peer['pose'][:2],
                          end_yaw=peer.get('goal_yaw') if peer.get('goal') is not None else None)
        if spot is None:
            return
        dodge['until'] = now + 1e9               # until the drive ends
        node.get_logger().info('dodge: peer route over the nano at (%.2f, %.2f) -> %s' % (ax, ay, spot))
        threading.Thread(target=run_dodge, args=spot, daemon=True).start()

    def run_dodge(x, y):
        cmd = [str(PROJECT / 'nano_drive.sh'), 'go', '%.3f:%.3f' % (x, y), '--duration', '40',
               '--no-yield']   # its first steps are on the peer's route: waiting there would defeat it
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=str(PROJECT))
            with lock:
                s['goal'] = dict(id='dodge', proc=proc, canceled=False)
            reason = None
            for line in proc.stdout:
                parsed = parse_drive_line(line.strip())
                if parsed and parsed[0] == 'stop':
                    reason = parsed[1]
            proc.wait()
            node.get_logger().info('dodge drive ended: %s' % reason)
        finally:
            with lock:
                s['goal'] = None
            dodge['until'] = time.monotonic() + DODGE_AGAIN_S

    if a.peer:
        host, _, port = a.peer.rpartition(':')
        threading.Thread(target=peer_loop, args=(host, int(port)), daemon=True).start()
        node.create_timer(.5, tick_peer)
    node.create_timer(.2, tick_fast)
    node.create_timer(1., tick_slow)

    # -- the nano's map for the server's map view (only right with an identity transform)
    if a.map_yaml and Path(a.map_yaml).exists():
        from nav_msgs.msg import OccupancyGrid
        from rviz_room_publisher import load_grid
        map_pub = node.create_publisher(OccupancyGrid, '/inspection/map', 1)
        local['/inspection/map'] = True
        grid = OccupancyGrid()
        w, h, res, origin, cells = load_grid(a.map_yaml)
        grid.header.frame_id = 'map'
        grid.info.width, grid.info.height, grid.info.resolution = w, h, res
        ox, oy, _ = tf.to_server(float(origin[0]), float(origin[1]))
        grid.info.origin.position.x, grid.info.origin.position.y = ox, oy
        grid.info.origin.orientation.z, grid.info.origin.orientation.w = math.sin(tf.yaw / 2), math.cos(tf.yaw / 2)
        grid.data = cells
        map_json = None

        def tick_map():
            nonlocal map_json
            grid.header.stamp = node.get_clock().now().to_msg()
            map_pub.publish(grid)
            if map_json is None:
                map_json = to_json_value(message_to_ordereddict(grid))
            publish_local('/inspection/map', map_json)
        node.create_timer(5., tick_map)

    # -- goals
    def goal_status(goal_id, state, code='', reason='', **extra):
        d = dict(goalId=goal_id, state=state, code=code, reason=reason, detoured=False, recoveries=0, **extra)
        emit(goal_status_pub, '/inspection/goal_status', String(data=json.dumps(d, ensure_ascii=False)))
        node.get_logger().info('goal %s %s %s %s' % (goal_id, state, code, reason))

    def run_goal(goal_id, x, y, yaw):
        nx, ny, nyaw = tf.to_nano(x, y, yaw or 0.)
        mode = 'go' if a.execute else 'dry'
        target = '%.3f:%.3f' % (nx, ny) if yaw is None else '%.3f:%.3f:%.1f' % (nx, ny, math.degrees(nyaw))
        cmd = [str(PROJECT / 'nano_drive.sh'), mode, target]
        start = server_pose()
        goal_status(goal_id, 'ACTIVE', plannedLength=None)
        for attempt in range(1 + DRIVE_RESUMES):
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=str(PROJECT))
            with lock:
                s['goal'] = dict(id=goal_id, proc=proc, canceled=False)
            reason = None
            for line in proc.stdout:
                parsed = parse_drive_line(line.strip())
                if parsed and parsed[0] == 'stop':
                    reason = parsed[1]
            proc.wait()
            with lock:
                canceled = s['goal'] is not None and s['goal']['canceled']
            if canceled or not a.execute or not drive_crashed(reason) or attempt == DRIVE_RESUMES:
                break
            # The run died on an error, not on the goal: start it again from where it stands.
            node.get_logger().warning('goal %s: run ended %r → resume %d/%d'
                                      % (goal_id, reason, attempt + 1, DRIVE_RESUMES))
            time.sleep(1.)
        with lock:
            s['goal'] = None
        end = server_pose()
        extra = {}
        if start and end:
            extra['traveled'] = round(math.hypot(end[0] - start[0], end[1] - start[1]), 3)
            extra['arrivalError'] = round(math.hypot(end[0] - x, end[1] - y), 3)
        if canceled:
            goal_status(goal_id, 'CANCELED', '', 'canceled', **extra)
            return
        state, code = stop_status(reason or 'no_output', not a.execute)
        goal_status(goal_id, state, code, reason or 'nano_drive.sh ended without a stop line', **extra)

    def on_goal(msg):
        try:
            g = json.loads(msg.data)
            goal_id, x, y = str(g['goalId']), float(g['x']), float(g['y'])
            yaw = float(g['yaw']) if g.get('yaw') is not None and math.isfinite(float(g['yaw'])) else None
        except (ValueError, KeyError, TypeError):
            node.get_logger().warning('bad goal: %r' % msg.data)
            return
        dodge['paused'] = False
        with lock:
            busy = s['goal'] is not None
        if busy:
            goal_status(goal_id, 'ABORTED', 'BUSY', '다른 목표 진행 중')
            return
        threading.Thread(target=run_goal, args=(goal_id, x, y, yaw), daemon=True).start()

    def on_cancel(msg):
        try:
            gid = json.loads(msg.data).get('goalId')
        except (ValueError, AttributeError):
            gid = msg.data
        dodge['paused'] = True            # stopped from the web: no stepping aside until the next goal
        with lock:
            g = s['goal']
            if g is None or gid not in ('*', g['id']):
                return
            g['canceled'] = True
        nano_stop(node)
        g['proc'].terminate()

    def on_align(msg):
        try:
            c = json.loads(msg.data)
        except ValueError:
            return
        state, code, reason, error = align_result(c.get('kind'), s['pose'])
        d = dict(cmdId=c.get('cmdId'), state=state, code=code, reason=reason, error=error)
        emit(align_status_pub, '/patrol/align_status', String(data=json.dumps(d, ensure_ascii=False)))

    node.create_subscription(String, '/inspection/goal', on_goal, 10)
    node.create_subscription(String, '/inspection/goal_cancel', on_cancel, 10)
    node.create_subscription(String, '/patrol/align', on_align, 10)

    # -- web arrow keys: /cmd_vel_teleop -> the nano's /cmd_vel with its motors enabled while used.
    # The web sends every 100 ms while a key is held and a zero on release; a silent link stops
    # the robot after TELEOP_HOLD_S. The /cmd_vel publisher exists only while driving
    # (nano_autonomy refuses to start while another /cmd_vel publisher is on the graph).
    from geometry_msgs.msg import Twist
    from std_srvs.srv import SetBool
    tele = dict(pub=None, last=0., enabled=False, warned=0.)
    enable_cli = node.create_client(SetBool, '/jetbot/enable')

    def set_enable(value):
        if not enable_cli.service_is_ready():
            node.get_logger().warning('teleop: no /jetbot/enable (nano off?)')
            return False
        enable_cli.call_async(SetBool.Request(data=value))
        tele['enabled'] = value
        return True

    def on_teleop(msg):
        now = time.monotonic()
        with lock:
            busy = s['goal'] is not None
        if busy:
            if now - tele['warned'] > 2:
                node.get_logger().warning('teleop ignored: a goal is running')
                tele['warned'] = now
            return
        lin, ang = teleop_command(msg.linear.x, msg.angular.z)
        if lin == 0 and ang == 0 and tele['pub'] is None:
            return
        if tele['pub'] is None:
            if not set_enable(True):
                return
            tele['pub'] = node.create_publisher(Twist, '/cmd_vel', 1)
            node.get_logger().info('teleop: motors on')
        out = Twist()
        out.linear.x, out.angular.z = lin, ang
        tele['pub'].publish(out)
        if lin or ang:
            tele['last'] = now

    def tick_teleop():
        if tele['pub'] is None:
            return
        idle = time.monotonic() - tele['last']
        if idle > TELEOP_HOLD_S:
            tele['pub'].publish(Twist())
        if idle > TELEOP_RELEASE_S:
            node.destroy_publisher(tele['pub'])
            tele['pub'] = None
            set_enable(False)
            node.get_logger().info('teleop: motors off')

    if not a.no_teleop:
        node.create_subscription(Twist, '/cmd_vel_teleop', on_teleop, 10)
        local['/cmd_vel_teleop'] = True
        node.create_timer(.1, tick_teleop)

    # -- websocket clients
    class Client:
        def __init__(self, conn):
            self.conn, self.subs, self.send_lock = conn, {}, threading.Lock()

        def send(self, obj):
            data = ws_frame(json.dumps(obj, ensure_ascii=False))
            with self.send_lock:
                self.conn.sendall(data)

        def deliver(self, topic, payload):
            sub = self.subs.get(topic)
            if sub is None:
                return
            now = time.monotonic()
            if now - sub['last'] < sub['throttle']:
                return
            sub['last'] = now
            try:
                self.send({'op': 'publish', 'topic': topic, 'msg': payload})
            except OSError:
                pass

        def handle(self, m):
            op = m.get('op')
            topic = m.get('topic')
            if op == 'subscribe':
                self.subs[topic] = dict(throttle=m.get('throttle_rate', 0) / 1000., last=0.)
                if topic not in local:
                    ros_subscribe(topic, m.get('type') or type_of(topic))
            elif op == 'unsubscribe':
                self.subs.pop(topic, None)
            elif op == 'advertise':
                ros_publisher(topic, m['type'])
            elif op == 'publish':
                pub = ros_pubs.get(topic)
                if pub is None:
                    t = m.get('type') or type_of(topic)
                    if not t:
                        return
                    pub = ros_publisher(topic, t)
                msg = pub.msg_type()
                set_message_fields(msg, m.get('msg', {}))
                pub.publish(msg)
                if topic == '/initialpose' and home_map:
                    seed_from_web(msg)
            elif op == 'call_service' and m.get('service') == '/rosapi/topics':
                names = node.get_topic_names_and_types()
                topics = sorted(set([n for n, _ in names]) | set(local) | {a.image_topic})
                types = [dict(names).get(t, [''])[0] for t in topics]
                self.send({'op': 'service_response', 'service': '/rosapi/topics', 'id': m.get('id'),
                           'values': {'topics': topics, 'types': types}, 'result': True})

    def type_of(topic):
        for name, types in node.get_topic_names_and_types():
            if name == topic and types:
                return types[0]
        return None

    def serve_ws(conn):
        f = conn.makefile('rb')
        request = b''
        while not request.endswith(b'\r\n\r\n'):
            line = f.readline()
            if not line:
                return
            request += line
        key = re.search(rb'Sec-WebSocket-Key: *(\S+)', request, re.I)
        if not key:
            conn.close()
            return
        conn.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                      'Sec-WebSocket-Accept: %s\r\n\r\n' % ws_accept_key(key.group(1).decode())).encode())
        client = Client(conn)
        clients.append(client)
        node.get_logger().info('server connected %s' % (conn.getpeername(),))

        def read(n):
            data = f.read(n)
            if len(data) < n:
                raise EOFError
            return data
        text = b''
        try:
            while True:
                opcode, payload, fin = ws_read_frame(read)
                if opcode == 8:
                    break
                if opcode == 9:
                    with client.send_lock:
                        conn.sendall(struct.pack('!BB', 0x8A, len(payload)) + payload)
                    continue
                if opcode in (1, 0):
                    text += payload
                    if fin:
                        try:
                            client.handle(json.loads(text))
                        except Exception as error:        # one bad message must not drop the link
                            node.get_logger().warning('ws message: %r' % error)
                        text = b''
        except (EOFError, OSError, ValueError):
            pass
        finally:
            clients.remove(client)
            conn.close()
            node.get_logger().info('server disconnected')

    def ws_loop():
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(('0.0.0.0', a.port))
        srv.listen(4)
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=serve_ws, args=(conn,), daemon=True).start()

    # -- video (web_video_server subset)
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Video(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path.startswith('/snapshot'):
                jpeg = s['jpeg']
                if jpeg is None:
                    self.send_error(503, 'no image yet')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(jpeg)))
                self.end_headers()
                self.wfile.write(jpeg)
            elif self.path.startswith('/stream'):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace;boundary=boundarydonotcross')
                self.end_headers()
                last = None
                try:
                    while True:
                        jpeg = s['jpeg']
                        if jpeg is not None and jpeg is not last:
                            last = jpeg
                            self.wfile.write(b'--boundarydonotcross\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n'
                                             % len(jpeg) + jpeg + b'\r\n')
                        time.sleep(.1)
                except OSError:
                    pass
            else:
                self.send_error(404)

    threading.Thread(target=ws_loop, daemon=True).start()
    video = ThreadingHTTPServer(('0.0.0.0', a.video_port), Video)
    threading.Thread(target=video.serve_forever, daemon=True).start()
    node.get_logger().info('rosbridge ws :%d, video :%d, %s, transform x %.3f y %.3f yaw %.1f deg' % (
        a.port, a.video_port, 'EXECUTE (motors on)' if a.execute else 'dry runs only',
        tf.x, tf.y, math.degrees(tf.yaw)))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        with lock:
            g = s['goal']
        if g is not None:
            nano_stop(node)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    import sys
    sys.path[:0] = [str(HERE), str(PROJECT / 'src/jetbot_stereo')]
    main()
