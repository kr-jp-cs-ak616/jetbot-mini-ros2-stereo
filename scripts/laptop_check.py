#!/usr/bin/env python3
"""Laptop: the image half of the nano's corridor checks, on the nano's own JPEG pairs.

Subscribes /stereo/{left,right}/image_raw/compressed + camera_info (ROS_DOMAIN_ID 16), runs
nano_autonomy.image_checks() (stereo corridor, wall floor lines, floor end) on the newest
synchronized pair and publishes:
  /laptop/check                 JSON for nano_autonomy (matched to its frames by header stamp)
  /nano/obstacle_scan           LaserScan of standing obstacles (as the nano made it)
  /stereo/depth, /stereo/depth/camera_info, /stereo/depth_color/compressed   for viewing
nano_autonomy uses /laptop/check while results keep coming (< 0.5 s apart, frames < 0.5 s
old) and checks its own images again when they stop. nano_depth pauses while they come.
No motor commands here.

  source /opt/ros/jazzy/setup.bash; source scripts/nano_env.sh
  ROS_DOMAIN_ID=16 python3 scripts/laptop_check.py
"""
import argparse
from pathlib import Path
import sys
from time import monotonic

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here))
sys.path.insert(1, str(here.parent / 'src' / 'jetbot_stereo'))
import numpy as np  # noqa: E402
import nano_autonomy as na  # noqa: E402
import stereo_obstacle as so  # noqa: E402

VIEW_EVERY_S = .2   # the --show window / view topic at most 5 times a second


def raw_disparity(cv2, checker, left_gray, right_gray):
    """The matcher's disparity before any filter (texture, left-right, blobs, horizontal edges)."""
    small = [cv2.resize(im, None, fx=so.SCALE, fy=so.SCALE, interpolation=cv2.INTER_AREA)
             for im in (left_gray, right_gray)]
    pad = so.NUM_DISPARITIES
    padded = [cv2.copyMakeBorder(im, 0, 0, pad, 0, cv2.BORDER_REPLICATE) for im in small]
    d = checker.matcher.compute(*padded)[:, pad:].astype(np.float32) / 16
    d[d <= 0] = np.nan
    return d


def check_view(cv2, color, disparity, image, geometry, args, stats='', raw=None):
    """What the laptop judged on one pair: left image with the standing points (red, as the web
    map's red points), the floor end (orange), the state; the depth colour image beside it."""
    view = color.copy()
    xyz, rows, cols = so.points_from_disparity(disparity, geometry)
    st = image['stereo']
    if len(xyz):
        lev = so.level_points(xyz, args.camera_pitch)
        h, _ = so.floor_heights(lev, args.camera_height)
        lat = lev[:, 0] - geometry['baseline'] / 2
        standing = ((h >= so.OBSTACLE_MIN_HEIGHT_M) & (h <= so.OBSTACLE_MAX_HEIGHT_M)
                    & (lev[:, 2] >= na.MIN_DEPTH_M) & (lev[:, 2] <= na.DEPTH_MARK_REACH_M)
                    & (np.abs(lat) <= na.DEPTH_MARK_HALF_M))
        k = view.shape[1] / disparity.shape[1]
        mask = np.zeros(view.shape[:2], np.uint8)
        rr = np.clip((rows[standing] * k).astype(int), 0, mask.shape[0] - 1)
        cc = np.clip((cols[standing] * k).astype(int), 0, mask.shape[1] - 1)
        mask[rr, cc] = 255
        view[cv2.dilate(mask, np.ones((5, 5), np.uint8)) > 0] = (0, 0, 255)
    for u, v, _, z in st.get('floor_line') or []:      # floor line: red within 1 m (marked), else green
        cv2.circle(view, (int(u), int(v)), 3, (0, 0, 255) if z <= na.DEPTH_MARK_REACH_M else (0, 200, 0), -1)
    fe = image.get('floor_end')
    if fe:
        cv2.putText(view, 'floor ends %.2f m' % fe['end_m'], (8, view.shape[0] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 140, 255), 2)
    size = (480, 360)

    def depth_panel(d, label):
        p = cv2.imdecode(np.frombuffer(na.depth_color_jpeg(cv2, d, geometry), np.uint8), cv2.IMREAD_COLOR)
        p = cv2.resize(p, size, interpolation=cv2.INTER_NEAREST)
        cv2.putText(p, label, (8, size[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
        return p
    panels = [cv2.resize(view, size)]
    if raw is not None:
        panels.append(depth_panel(raw, 'before filters (red near .. blue 2.5 m)'))
    panels.append(depth_panel(disparity, 'after filters (used)'))
    out = np.hstack(panels)
    text = 'stereo %s  clear %s  red cells %d  %s' % (
        st.get('state'), '-' if st.get('clearance_m') is None else '%.2f m' % st['clearance_m'],
        len(st.get('depth_xz') or []), stats)
    cv2.rectangle(out, (0, 0), (out.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(out, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
    return out


SYNC_S = .04      # left/right header stamps at most this far apart (as on the nano)


def newest_pair(frames, last):
    """Newest (left, right) entries with stamps within SYNC_S, newer than `last` (left stamp)."""
    for left in reversed(frames['left']):
        if last is not None and left[0] <= last + 1e-9:
            return None
        best = min(frames['right'], key=lambda r: abs(r[0] - left[0]), default=None)
        if best is not None and abs(best[0] - left[0]) <= SYNC_S:
            return left, best
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    # Must match nano_autonomy's values (it rejects results computed with other ones).
    parser.add_argument('--check-distance', type=float, default=.5)
    parser.add_argument('--camera-height', type=float, default=.103)
    parser.add_argument('--camera-pitch', type=float, default=so.DEFAULT_PITCH_DEG)
    parser.add_argument('--partition-height', type=float, default=.2)
    parser.add_argument('--wall-scale', type=float, default=1.)
    parser.add_argument('--no-floor-end', action='store_true')
    parser.add_argument('--no-depth-topics', action='store_true', help='only /laptop/check')
    parser.add_argument('--workers', type=int, default=3,
                        help='pairs checked at once, each in its own process (same result per pair)')
    parser.add_argument('--show', action='store_true',
                        help='window with what each check saw (also /laptop/check_view/compressed)')
    parser.add_argument('--stereo-highpass', type=float, default=0.,
                        help='match the stereo pair high-passed with this blur sigma (px, 20 = plan #1; 0 off)')
    parser.add_argument('--near-guard', action='store_true',
                        help="no 'clear' when something nearer than the stereo range fills the corridor")
    args = parser.parse_args()
    so.NEAR_GUARD = args.near_guard

    import collections
    import cv2
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
    image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('laptop_check')
    log = node.get_logger()
    check_pub = node.create_publisher(String, na.LAPTOP_TOPIC, 5)
    depth_pubs = (node.create_publisher(Image, '/stereo/depth', 1),
                  node.create_publisher(CameraInfo, '/stereo/depth/camera_info', 1),
                  node.create_publisher(LaserScan, '/nano/obstacle_scan', 1))
    color_pub = node.create_publisher(CompressedImage, '/stereo/depth_color/compressed', 1)
    view_pub = node.create_publisher(CompressedImage, '/laptop/check_view/compressed', 1)
    s = dict(view_pub=view_pub, view_time=0., rate='', infos={}, frames=dict(left=collections.deque(maxlen=6), right=collections.deque(maxlen=6)),
             last=None, rect=None, geometry=None, checker=None, done=[], report=monotonic())

    def on_info(side, m):
        if side not in s['infos']:
            s['infos'][side] = dict(k=list(m.k), d=list(m.d), r=list(m.r), p=list(m.p), size=(m.width, m.height))

    def on_image(side, m):
        s['frames'][side].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, monotonic(), m))

    for side in ('left', 'right'):
        node.create_subscription(CameraInfo, '/stereo/%s/camera_info' % side,
                                 lambda m, side=side: on_info(side, m), qos_profile_sensor_data)
        # Reliable, depth 1: the nano sends pictures in 1.4 KB pieces (config/fastdds_small_udp.xml) and resends
        # only the lost pieces to a reliable reader; best effort lost about half the pictures on Wi-Fi (2026-12-22)
        node.create_subscription(CompressedImage, '/stereo/%s/image_raw/compressed' % side,
                                 lambda m, side=side: on_image(side, m), image_qos)
    log.info('laptop_check: %s from the nano JPEG pairs' % na.LAPTOP_TOPIC)
    try:
        loop(args, node, log, s, check_pub, depth_pubs, color_pub, cv2, rclpy, CameraInfo, CompressedImage, Image,
             LaserScan, String)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


# ---- checks in worker processes: the same image_checks per pair, two pairs at a time (2026-12-22) ----
_W = {}


def _worker_init(infos, args):
    import cv2
    _W.update(cv2=cv2, args=args, infos=infos, rect=na.Rectifier(cv2, infos, infos['left']['size']),
              geometry=so.stereo_geometry(infos['left']['p'], infos['right']['p'], np.eye(3).ravel()))
    _W['checker'] = so.StereoObstacle(_W['geometry'], args.camera_height, args.camera_pitch,
                                     highpass_px=args.stereo_highpass)
    so.NEAR_GUARD = args.near_guard


def _worker_check(left_jpg, right_jpg, tl, tr, want_view, rate):
    """One pair: (message, ms, image, disparity, depth colour jpeg or None, view jpeg or None)."""
    cv2, args = _W['cv2'], _W['args']
    t0 = monotonic()
    color = _W['rect']('left', cv2.imdecode(np.frombuffer(left_jpg, np.uint8), cv2.IMREAD_COLOR))
    gray_r = _W['rect']('right', cv2.imdecode(np.frombuffer(right_jpg, np.uint8), cv2.IMREAD_GRAYSCALE))
    image, disparity = na.image_checks(cv2, _W['checker'], _W['geometry'], _W['infos']['left'], color, gray_r, args)
    message = na.offload_message(image, tl, tr, args)
    ms = (monotonic() - t0) * 1000
    depth_jpg = None if args.no_depth_topics else na.depth_color_jpeg(cv2, disparity, _W['geometry'])
    view_jpg = None
    if want_view:
        raw = raw_disparity(cv2, _W['checker'], cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), gray_r)
        view = check_view(cv2, color, disparity, image, _W['geometry'], args, rate, raw)
        view_jpg = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
    return message, ms, image, disparity, depth_jpg, view_jpg


def loop(args, node, log, s, check_pub, depth_pubs, color_pub, cv2, rclpy, CameraInfo, CompressedImage, Image,
         LaserScan, String):
    import concurrent.futures
    import multiprocessing
    pool, running = None, {}            # future -> (left stamp, left msg, monotonic of the older frame)
    newest_sent = -1.
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.005 if running else .02)
        for _ in range(10):                       # take in what queued during the last check
            rclpy.spin_once(node, timeout_sec=0.)
        now = monotonic()
        if now - s['report'] >= 5.:
            done, s['done'], s['report'] = s['done'], [], now
            if done:
                log.info('%.1f checks/s, check %d ms, frame age at send %d ms (median)' % (
                    len(done) / 5., np.median([d[0] for d in done]), np.median([d[1] for d in done])))
                s['rate'] = '%.1f checks/s  %d ms' % (len(done) / 5., np.median([d[0] for d in done]))
            else:
                log.info('no stereo pairs (nano cameras on? ROS_DOMAIN_ID=16, ROS_STATIC_PEERS?)')
        if {'left', 'right'} - set(s['infos']):
            continue
        if pool is None:
            s['geometry'] = so.stereo_geometry(s['infos']['left']['p'], s['infos']['right']['p'], np.eye(3).ravel())
            s['checker'] = so.StereoObstacle(s['geometry'], args.camera_height, args.camera_pitch,
                                             highpass_px=args.stereo_highpass)
            pool = concurrent.futures.ProcessPoolExecutor(
                args.workers, mp_context=multiprocessing.get_context('spawn'),
                initializer=_worker_init, initargs=(s['infos'], args))
        for fut in [f for f in running if f.done()]:
            tl, left, older = running.pop(fut)
            try:
                message, ms, image, disparity, depth_jpg, view_jpg = fut.result()
            except Exception as error:   # an odd frame: skip it
                log.warn('check: %r' % error)
                continue
            if tl <= newest_sent:        # a newer pair already went out: the nano keeps the newest
                continue
            newest_sent = tl
            check_pub.publish(String(data=message))
            s['done'].append((ms, (monotonic() - older) * 1000))
            try:
                publish_extras(args, s, cv2, image, disparity, depth_jpg, view_jpg, left, depth_pubs, color_pub,
                               CompressedImage, Image, CameraInfo, LaserScan)
            except Exception as error:
                log.warn('view: %r' % error)
        if len(running) >= args.workers:
            continue
        pair = newest_pair(s['frames'], s['last'])
        if pair is None:
            continue
        (tl, ml, left), (tr, mr, right) = pair
        s['last'] = tl
        want_view = args.show and monotonic() - s['view_time'] >= VIEW_EVERY_S
        if want_view:
            s['view_time'] = monotonic()
        fut = pool.submit(_worker_check, bytes(left.data), bytes(right.data), tl, tr, want_view, s['rate'])
        running[fut] = (tl, left, min(ml, mr))


def publish_extras(args, s, cv2, image, disparity, depth_jpg, view_jpg, left, depth_pubs, color_pub,
                   CompressedImage, Image, CameraInfo, LaserScan):
    if not args.no_depth_topics:
        for pub, msg in zip(depth_pubs, na.depth_messages(disparity, s['geometry'],
                                                          image['stereo'].get('depth_xz'), left.header.stamp,
                                                          Image, CameraInfo, LaserScan)):
            pub.publish(msg)
        jpg = CompressedImage()
        jpg.header.stamp, jpg.header.frame_id, jpg.format = left.header.stamp, 'stereo_left', 'jpeg'
        jpg.data = depth_jpg
        color_pub.publish(jpg)
    if view_jpg is not None:
        msg = CompressedImage()
        msg.header.stamp, msg.header.frame_id, msg.format = left.header.stamp, 'stereo_left', 'jpeg'
        msg.data = view_jpg
        s['view_pub'].publish(msg)
        try:
            cv2.imshow('laptop check (nano stereo)', cv2.imdecode(np.frombuffer(view_jpg, np.uint8), cv2.IMREAD_COLOR))
            cv2.waitKey(1)
        except cv2.error:            # no display: the topic only
            pass


if __name__ == '__main__':
    main()
