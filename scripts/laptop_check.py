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
    args = parser.parse_args()

    import collections
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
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
    s = dict(infos={}, frames=dict(left=collections.deque(maxlen=6), right=collections.deque(maxlen=6)),
             last=None, rect=None, geometry=None, checker=None, done=[], report=monotonic())

    def on_info(side, m):
        if side not in s['infos']:
            s['infos'][side] = dict(k=list(m.k), d=list(m.d), r=list(m.r), p=list(m.p), size=(m.width, m.height))

    def on_image(side, m):
        s['frames'][side].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, monotonic(), m))

    for side in ('left', 'right'):
        node.create_subscription(CameraInfo, '/stereo/%s/camera_info' % side,
                                 lambda m, side=side: on_info(side, m), qos_profile_sensor_data)
        node.create_subscription(CompressedImage, '/stereo/%s/image_raw/compressed' % side,
                                 lambda m, side=side: on_image(side, m), qos_profile_sensor_data)
    log.info('laptop_check: %s from the nano JPEG pairs' % na.LAPTOP_TOPIC)
    try:
        loop(args, node, log, s, check_pub, depth_pubs, color_pub, cv2, rclpy, CameraInfo, CompressedImage, Image,
             LaserScan, String)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


def loop(args, node, log, s, check_pub, depth_pubs, color_pub, cv2, rclpy, CameraInfo, CompressedImage, Image,
         LaserScan, String):
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.02)
        for _ in range(10):                       # take in what queued during the last check
            rclpy.spin_once(node, timeout_sec=0.)
        now = monotonic()
        if now - s['report'] >= 5.:
            done, s['done'], s['report'] = s['done'], [], now
            if done:
                log.info('%.1f checks/s, check %d ms, frame age at send %d ms (median)' % (
                    len(done) / 5., np.median([d[0] for d in done]), np.median([d[1] for d in done])))
            else:
                log.info('no stereo pairs (nano cameras on? ROS_DOMAIN_ID=16, ROS_STATIC_PEERS?)')
        if {'left', 'right'} - set(s['infos']):
            continue
        pair = newest_pair(s['frames'], s['last'])
        if pair is None:
            continue
        (tl, ml, left), (tr, mr, right) = pair
        s['last'] = tl
        if s['rect'] is None:
            s['rect'] = na.Rectifier(cv2, s['infos'], s['infos']['left']['size'])
            s['geometry'] = so.stereo_geometry(s['infos']['left']['p'], s['infos']['right']['p'], np.eye(3).ravel())
            s['checker'] = so.StereoObstacle(s['geometry'], args.camera_height, args.camera_pitch)
        t0 = monotonic()
        try:
            color = s['rect']('left', cv2.imdecode(np.frombuffer(left.data, np.uint8), cv2.IMREAD_COLOR))
            gray_r = s['rect']('right', cv2.imdecode(np.frombuffer(right.data, np.uint8), cv2.IMREAD_GRAYSCALE))
            image, disparity = na.image_checks(cv2, s['checker'], s['geometry'], s['infos']['left'],
                                               color, gray_r, args)
            check_pub.publish(String(data=na.offload_message(image, tl, tr, args)))
            s['done'].append(((monotonic() - t0) * 1000, (monotonic() - min(ml, mr)) * 1000))
            if not args.no_depth_topics:
                for pub, msg in zip(depth_pubs, na.depth_messages(disparity, s['geometry'],
                                                                  image['stereo'].get('depth_xz'), left.header.stamp,
                                                                  Image, CameraInfo, LaserScan)):
                    pub.publish(msg)
                jpg = CompressedImage()
                jpg.header.stamp, jpg.header.frame_id, jpg.format = left.header.stamp, 'stereo_left', 'jpeg'
                jpg.data = na.depth_color_jpeg(cv2, disparity, s['geometry'])
                color_pub.publish(jpg)
        except Exception as error:   # an odd frame: skip it
            log.warn('check: %r' % error)


if __name__ == '__main__':
    main()
