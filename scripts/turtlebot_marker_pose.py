#!/usr/bin/env python3
"""TurtleBot position and heading from the surveyed ArUco markers, read-only over its rosbridge.

Run on the laptop (source /opt/ros/jazzy/setup.bash first, for the shared marker code).
TurtleBot just started (no AMCL pose): --init starts AMCL from a marker, then fits the lidar to the
map walls and restarts AMCL there if the marker start was off (a moved marker):
    python3 scripts/turtlebot_marker_pose.py [--host 192.168.0.187] [--show]

Subscribes to /camera/image_raw/compressed, /camera/camera_info, /amcl_pose (not
/inspection/map_pose: that one sat ~1.3 m off AMCL on 2026-12-16) and /tf_static;
publishes nothing and changes nothing on the TurtleBot unless --correct (MarkerAssist: lidar first,
the marker only nudges AMCL part way when the robot is still and the two disagree). Each detected surveyed marker gives the
camera pose (explore_localize.camera_pose), moved back to base_footprint by the static camera
offset; printed next to AMCL and the difference. The TurtleBot's camera_info is empty
(uncalibrated), so fx falls back to --fx: 1306 px (measured), near the IMX219 (3.04 mm lens, 1.12 um pixels: 1357 px) in its
2x2-binned 1640x1232 mode, of which the 640x480 image is the centre crop (about 26.5 deg wide, not
the full 62.2 deg). Checked 2026-12-16: marker 29 about 330 px tall at 0.61 m measured from the wall
gives 1342 px; marker 29 at 0.695 m tape-measured perpendicular (0.722 m with 1357) gives 1306,
the default. The 62.2 deg guess made every range about 2.5x too short.
"""

import argparse
import base64
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here))
from explore_localize import camera_pose, load_markers, rodrigues  # noqa: E402
from nano_patrol_bridge import ws_client_connect, ws_client_frame, ws_read_frame  # noqa: E402
from record_aruco_range_sample import marker_detector, tag_observation  # noqa: E402

DEFAULT_FX_PX = 1306.
DEFAULT_CAMERA_FORWARD_M = .076   # base_link->camera_link->camera_rgb_frame x (tf_static)


def yaw_of(q):
    return math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']), 1 - 2 * (q['y'] ** 2 + q['z'] ** 2))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def marker_from_pose(obs, pose, forward):
    """Where the marker is on the map (x, y, normal yaw deg) if the base pose is right: to
    re-survey a marker from a trusted AMCL pose."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    map_from_optical = np.array([[s, 0, c], [-c, 0, s], [0, -1, 0.]])   # optical x right, y down, z ahead
    center = np.array([pose[0] + forward * c, pose[1] + forward * s, 0.]) + map_from_optical @ np.asarray(
        obs['center_optical_m'], float)
    normal = (map_from_optical @ rodrigues(obs['rotation_vector_rad']))[:, 2]
    return float(center[0]), float(center[1]), math.degrees(math.atan2(normal[1], normal[0]))


class MarkerAssist:
    """Lidar first, marker second: AMCL is nudged toward the marker only when the robot is still,
    one marker has been read steadily for WINDOW_S, and the two disagree by more than the
    marker's own noise. The nudge is part way (--weight) and leaves AMCL a covariance it will
    keep refining from the scan; a disagreement too large to be AMCL drift (MAX_*) is logged and
    left to the lidar."""
    WINDOW_S, MIN_SAMPLES = 2., 8
    MARKER_SPREAD_M, MARKER_SPREAD_DEG = .03, 2.
    STILL_M, STILL_DEG = .02, 1.
    MIN_DIFF_M, MIN_DIFF_DEG = .06, 3.
    MAX_DIFF_M, MAX_DIFF_DEG = .6, 25.
    INTERVAL_S = 15.
    STD_M, STD_DEG = .08, 4.

    def __init__(self, weight, send):
        self.weight, self.send = weight, send
        self.samples = []            # (t, marker, (x, y, yaw), amcl)
        self.last = -1e9
        self.last_reason = None

    def add(self, t, marker_id, pose, amcl):
        self.samples = [s for s in self.samples if t - s[0] <= self.WINDOW_S and s[1] == marker_id]
        self.samples.append((t, marker_id, pose, amcl))
        if t - self.last < self.INTERVAL_S or len(self.samples) < self.MIN_SAMPLES:
            return None
        P = np.array([s[2] for s in self.samples])
        A = np.array([s[3] for s in self.samples])

        def spread(a):
            xy = np.linalg.norm(a[:, :2] - np.median(a[:, :2], axis=0), axis=1).max()
            yaw = np.degrees(np.abs(np.arctan2(np.sin(a[:, 2] - a[0, 2]), np.cos(a[:, 2] - a[0, 2])))).max()
            return xy, yaw
        if any(v > lim for v, lim in zip(spread(P), (self.MARKER_SPREAD_M, self.MARKER_SPREAD_DEG))):
            return self.skip('marker_unsteady')
        if any(v > lim for v, lim in zip(spread(A), (self.STILL_M, self.STILL_DEG))):
            return self.skip('moving')
        mx, my = np.median(P[:, :2], axis=0)
        myaw = math.atan2(np.sin(P[:, 2]).mean(), np.cos(P[:, 2]).mean())
        ax, ay, ayaw = A[-1]
        dxy, dyaw = math.hypot(mx - ax, my - ay), math.degrees(wrap(myaw - ayaw))
        if dxy < self.MIN_DIFF_M and abs(dyaw) < self.MIN_DIFF_DEG:
            return self.skip('agrees')
        if dxy > self.MAX_DIFF_M or abs(dyaw) > self.MAX_DIFF_DEG:
            return self.skip('too_far_left_to_lidar')
        w = self.weight
        new = (ax + w * (mx - ax), ay + w * (my - ay), ayaw + w * math.radians(dyaw))
        self.last, self.last_reason = t, None
        sent = self.send(new, self.STD_M, math.radians(self.STD_DEG)) if self.send else False
        return dict(marker=marker_id, diff_m=round(dxy, 3), diff_yaw_deg=round(dyaw, 1), sent=sent,
                    pose=[round(new[0], 3), round(new[1], 3), round(math.degrees(new[2]), 1)])

    def skip(self, reason):
        self.last_reason = reason
        return None


SCAN_FORWARD_M = -.064      # base_scan ahead of base_footprint (TurtleBot3 Waffle Pi)
FIT_CLIP_M = .3


def map_distance(grid_msg):
    """(distance-to-wall image in m, resolution, origin x, origin y) of an OccupancyGrid message."""
    info = grid_msg['info']
    w, h, res = info['width'], info['height'], info['resolution']
    occ = (np.array(grid_msg['data'], np.int16).reshape(h, w) > 50).astype(np.uint8)
    dist = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) * res
    return dist, res, info['origin']['position']['x'], info['origin']['position']['y']


def scan_points(scan_msg, max_range=3.5):
    """Scan points (x forward, y left) in base_footprint."""
    r = np.array([v if v is not None else np.nan for v in scan_msg['ranges']], float)
    a = scan_msg['angle_min'] + np.arange(len(r)) * scan_msg['angle_increment']
    ok = np.isfinite(r) & (r > .12) & (r < max_range)
    return np.column_stack((r[ok] * np.cos(a[ok]) + SCAN_FORWARD_M, r[ok] * np.sin(a[ok])))


def fit_score(dmap, pts, pose):
    """Mean distance (clipped) of the scan points, put at pose, to the map's walls."""
    dist, res, ox, oy = dmap
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    gx = x + pts[:, 0] * c - pts[:, 1] * s_
    gy = y + pts[:, 0] * s_ + pts[:, 1] * c
    j, i = ((gx - ox) / res).astype(int), ((gy - oy) / res).astype(int)
    h, w = dist.shape
    v = (i >= 0) & (i < h) & (j >= 0) & (j < w)
    d = np.full(len(pts), FIT_CLIP_M)
    d[v] = np.minimum(dist[i[v], j[v]], FIT_CLIP_M)
    return float(d.mean())


def lidar_fit(dmap, pts, pose, reach_m=.5, reach_deg=10.):
    """Pose near `pose` where the scan sits best on the map walls: (pose, score), coarse to fine."""
    best = (fit_score(dmap, pts, pose), pose)
    for step_m, step_deg, span_m, span_deg in ((.05, 2., reach_m, reach_deg), (.01, .5, .05, 2.)):
        cx, cy, cyaw = best[1]
        for dth in np.radians(np.arange(-span_deg, span_deg + 1e-6, step_deg)):
            for dx in np.arange(-span_m, span_m + 1e-6, step_m):
                for dy in np.arange(-span_m, span_m + 1e-6, step_m):
                    cand = (cx + dx, cy + dy, cyaw + dth)
                    sc = fit_score(dmap, pts, cand)
                    if sc < best[0]:
                        best = (sc, cand)
    return best[1], best[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--host', default='192.168.0.187')
    ap.add_argument('--port', type=int, default=9090)
    ap.add_argument('--markers', default=str(here.parent / 'docs/markers/old_map-markers-turtlebot.json'))
    ap.add_argument('--rate-ms', type=int, default=200, help='image throttle')
    ap.add_argument('--fx', type=float, default=DEFAULT_FX_PX, help='focal length px when camera_info is empty')
    ap.add_argument('--max-range', type=float, default=1.5)
    ap.add_argument('--show', action='store_true', help='window with the detections')
    ap.add_argument('--correct', action='store_true',
                    help='publish the marker nudge to the TurtleBot /initialpose (default: only log it)')
    ap.add_argument('--init', action='store_true',
                    help='no /amcl_pose yet (TurtleBot just started): send one /initialpose from 5 steady marker '
                         'views (lidar AMCL takes over from there)')
    ap.add_argument('--weight', type=float, default=.5, help='part of the marker-AMCL gap a nudge closes')
    ap.add_argument('--log', default=str(here.parent / 'captures/turtlebot_marker_pose.jsonl'))
    args = ap.parse_args()

    markers = load_markers(args.markers)
    detect = marker_detector()
    # Started together with the TurtleBot launch: wait for its rosbridge instead of failing
    waited = 0
    while True:
        try:
            sock = ws_client_connect(args.host, args.port)
            break
        except OSError as error:
            if waited % 10 == 0:
                print('waiting for rosbridge %s:%d (%s)' % (args.host, args.port, error), flush=True)
            waited += 2
            time.sleep(2.)
    for topic, typ, rate in [('/camera/image_raw/compressed', 'sensor_msgs/msg/CompressedImage', args.rate_ms),
                             ('/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 2000),
                             ('/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', 0),
                             ('/tf_static', 'tf2_msgs/msg/TFMessage', 0)] + (
            [('/map', 'nav_msgs/msg/OccupancyGrid', 0), ('/scan', 'sensor_msgs/msg/LaserScan', 1000)]
            if args.init else []):
        sock.sendall(ws_client_frame(json.dumps(dict(op='subscribe', topic=topic, type=typ, throttle_rate=rate))))
    read = sock.makefile('rb').read
    send = None
    if args.correct or args.init:
        sock.sendall(ws_client_frame(json.dumps(dict(op='advertise', topic='/initialpose',
                                                     type='geometry_msgs/msg/PoseWithCovarianceStamped'))))

        def send(pose, std_m, std_yaw):
            cov = [0.] * 36
            cov[0] = cov[7] = std_m ** 2
            cov[35] = std_yaw ** 2
            sock.sendall(ws_client_frame(json.dumps(dict(op='publish', topic='/initialpose', msg=dict(
                header=dict(frame_id='map', stamp=dict(sec=0, nanosec=0)),
                pose=dict(pose=dict(position=dict(x=pose[0], y=pose[1], z=0.),
                                    orientation=dict(x=0., y=0., z=math.sin(pose[2] / 2), w=math.cos(pose[2] / 2))),
                          covariance=cov))))))
            return True
    assist = MarkerAssist(args.weight, send if args.correct else None)
    init_views, init_sent = [], False
    dmap, scan, fit_done, fit_after = None, None, False, None
    Path(args.log).parent.mkdir(parents=True, exist_ok=True)
    log = open(args.log, 'a')
    K = D = None
    calibrated = False
    forward = DEFAULT_CAMERA_FORWARD_M
    amcl = None
    print('connected to %s:%d; markers %s' % (args.host, args.port, sorted(markers)), flush=True)
    buf = b''
    while True:
        _op, payload, fin = ws_read_frame(read)
        buf += payload
        if not fin:
            continue
        msg = json.loads(buf)
        buf = b''
        topic, m = msg.get('topic'), msg.get('msg') or {}
        if args.init and init_sent and not amcl and time.monotonic() > fit_after + 7.:
            # AMCL was not up yet when the start went out: send it again from the next steady views
            init_sent, init_views = False, []
            print('no AMCL pose 10 s after the start: sending it again', flush=True)
        if topic == '/amcl_pose':
            p = m['pose']['pose']
            amcl = (p['position']['x'], p['position']['y'], yaw_of(p['orientation']))
        elif topic == '/map':
            dmap = map_distance(m)
        elif topic == '/scan':
            scan = m
            if (args.init and not fit_done and amcl and dmap is not None
                    and (fit_after is None or time.monotonic() >= fit_after)):
                # The marker start (or an old AMCL pose) can be off if a marker was moved: fit the
                # lidar to the map walls around AMCL and restart AMCL there when that is clearly better
                # (2026-12-22: marker 29 moved, the start was 0.37 m off, 47% -> 77% of points on walls).
                pts = scan_points(scan)
                before = fit_score(dmap, pts, amcl)
                fitted, after = lidar_fit(dmap, pts, amcl)
                shift = math.hypot(fitted[0] - amcl[0], fitted[1] - amcl[1])
                turn = abs(math.degrees(wrap(fitted[2] - amcl[2])))
                fit_done = True
                rec = dict(t=round(time.time(), 2), lidar_fit=[round(fitted[0], 3), round(fitted[1], 3),
                                                              round(math.degrees(fitted[2]), 1)],
                           amcl=[round(amcl[0], 3), round(amcl[1], 3), round(math.degrees(amcl[2]), 1)],
                           score_before=round(before, 3), score_after=round(after, 3))
                if after < .7 * before and (shift > .05 or turn > 2.):
                    send(fitted, .05, math.radians(3.))
                    rec['sent'] = True
                    print('SENT lidar-fitted initialpose x=%.3f y=%.3f yaw=%.1f (moved %.2f m %.1f deg, '
                          'wall gap %.3f -> %.3f m): check the marker file if a marker gave the start' % (
                              fitted[0], fitted[1], math.degrees(fitted[2]), shift, turn, before, after), flush=True)
                else:
                    print('lidar fit agrees with AMCL (moved %.2f m %.1f deg, wall gap %.3f -> %.3f m)' % (
                        shift, turn, before, after), flush=True)
                log.write(json.dumps(rec) + '\n')
                log.flush()
                if not args.show and not args.correct:
                    # Start done: stop pulling the camera and scan over Wi-Fi (~200 KB/s that the nano needs)
                    for t in ('/camera/image_raw/compressed', '/scan', '/map'):
                        sock.sendall(ws_client_frame(json.dumps(dict(op='unsubscribe', topic=t))))
                    print('start done: camera and scan unsubscribed (Ctrl+C stops the TurtleBot launch too)', flush=True)
        elif topic == '/camera/camera_info':
            k = m.get('k') or []
            if len(k) == 9 and min(k[0], k[4]) > 0:
                K, D, calibrated = np.array(k, float).reshape(3, 3), np.array(m.get('d') or [0] * 5, float), True
        elif topic == '/tf_static':
            tf = {t['child_frame_id']: t['transform']['translation'] for t in m.get('transforms', [])}
            if 'camera_link' in tf:
                forward = tf['camera_link']['x'] + tf.get('camera_rgb_frame', {'x': 0})['x']
        elif topic == '/camera/image_raw/compressed':
            color = cv2.imdecode(np.frombuffer(base64.b64decode(m['data']), np.uint8), cv2.IMREAD_COLOR)
            if color is None:
                continue
            h, w = color.shape[:2]
            if not calibrated:
                fx = args.fx
                K, D = np.array([[fx, 0, w / 2], [0, fx, h / 2], [0, 0, 1.]]), np.zeros(5)
            gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
            result = detect(gray)
            ids = [] if result[1] is None else [int(i) for i in result[1].ravel()]
            lines = []
            for marker_id in ids:
                if marker_id not in markers:
                    continue
                obs = tag_observation(gray, K, marker_id, markers[marker_id]['side_m'],
                                      lambda _image: result, distortion=D)
                if obs is None or obs['range_m'] > args.max_range:
                    continue
                try:
                    cx, cy, cyaw = camera_pose(obs, markers[marker_id])
                except ValueError:
                    continue
                x, y = cx - forward * math.cos(cyaw), cy - forward * math.sin(cyaw)
                rec = dict(t=round(time.time(), 2), marker=marker_id, range_m=round(obs['range_m'], 3),
                           x=round(x, 3), y=round(y, 3), yaw_deg=round(math.degrees(cyaw), 1),
                           calibrated=calibrated)
                line = 'm%d  %.2fm  marker x=%.2f y=%.2f yaw=%.0f' % (marker_id, obs['range_m'], x, y,
                                                                     math.degrees(cyaw))
                if args.init and not amcl and not init_sent:
                    # A start for AMCL: 5 views in a row agreeing within 3 cm / 2 deg.
                    init_views = [v for v in init_views if math.hypot(v[0] - x, v[1] - y) <= .03
                                  and abs(math.degrees(wrap(v[2] - cyaw))) <= 2.] + [(x, y, cyaw)]
                    if len(init_views) >= 5:
                        ax = sum(v[0] for v in init_views) / len(init_views)
                        ay = sum(v[1] for v in init_views) / len(init_views)
                        ayaw = math.atan2(sum(math.sin(v[2]) for v in init_views), sum(math.cos(v[2]) for v in init_views))
                        send((ax, ay, ayaw), .1, math.radians(5.))
                        init_sent = True
                        fit_after = time.monotonic() + 3.     # let AMCL take the start first
                        rec.update(initialpose=[round(ax, 3), round(ay, 3), round(math.degrees(ayaw), 1)])
                        print('SENT initialpose from m%d: x=%.3f y=%.3f yaw=%.1f' % (
                            marker_id, ax, ay, math.degrees(ayaw)), flush=True)
                if amcl:
                    dxy = math.hypot(x - amcl[0], y - amcl[1])
                    dyaw = math.degrees(wrap(cyaw - amcl[2]))
                    rec.update(amcl=[round(amcl[0], 3), round(amcl[1], 3), round(math.degrees(amcl[2]), 1)],
                               diff_m=round(dxy, 3), diff_yaw_deg=round(dyaw, 1))
                    line += ' | amcl x=%.2f y=%.2f yaw=%.0f | diff %.2fm %+.0fdeg' % (
                        amcl[0], amcl[1], math.degrees(amcl[2]), dxy, dyaw)
                    mx, my, myaw = marker_from_pose(obs, amcl, forward)
                    rec.update(marker_from_amcl=[round(mx, 3), round(my, 3), round(myaw, 1)])
                    line += ' | m%d by amcl x=%.2f y=%.2f n=%.0f' % (marker_id, mx, my, myaw)
                    nudge = assist.add(time.monotonic(), marker_id, (x, y, cyaw), amcl)
                    if nudge:
                        rec.update(nudge=nudge)
                        print('%s nudge toward m%d: %s' % ('SENT' if nudge['sent'] else 'would send',
                                                            marker_id, nudge), flush=True)
                print(line, flush=True)
                log.write(json.dumps(rec) + '\n')
                log.flush()
                lines.append(line)
            if args.show:
                if result[0] is not None and len(ids):
                    cv2.aruco.drawDetectedMarkers(color, result[0], result[1])
                for i, text in enumerate(lines or ['no surveyed marker']):
                    cv2.putText(color, text[:70], (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1)
                cv2.imshow('turtlebot marker pose', color)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break


if __name__ == '__main__':
    main()
