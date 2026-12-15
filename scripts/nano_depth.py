#!/usr/bin/env python3
"""Always-on stereo depth for viewing (rviz, the web): /stereo/depth (32FC1 m, half size),
/stereo/depth/camera_info and /nano/obstacle_scan (LaserScan of standing obstacles within 1 m).

Uses the same stereo matching and obstacle filters as nano_autonomy. While nano_autonomy runs
it publishes these topics itself from every check, so this node pauses then (the Nano's CPU
cannot run two stereo matchers without slowing the drive checks). It also pauses while
scripts/laptop_check.py on the laptop publishes them (/laptop/check seen in the last 3 s).
"""
import argparse
import math
import os
import sys
from pathlib import Path
from time import monotonic

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, '/config/nano_autonomy')
import numpy as np  # noqa: E402
import nano_autonomy as na  # noqa: E402
import stereo_obstacle as so  # noqa: E402


def autonomy_running():
    for pid in os.listdir('/proc'):
        if pid.isdigit():
            try:
                if b'nano_autonomy.py' in Path('/proc/%s/cmdline' % pid).read_bytes():
                    return True
            except OSError:
                pass
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--rate', type=float, default=1., help='depth images a second (max)')
    parser.add_argument('--camera-height', type=float, default=.103)
    parser.add_argument('--camera-pitch', type=float, default=so.DEFAULT_PITCH_DEG)
    args = parser.parse_args()
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('nano_depth')
    pubs = (node.create_publisher(Image, '/stereo/depth', 1),
            node.create_publisher(CameraInfo, '/stereo/depth/camera_info', 1),
            node.create_publisher(LaserScan, '/nano/obstacle_scan', 1))
    color_pub = node.create_publisher(CompressedImage, '/stereo/depth_color/compressed', 1)
    # scripts/laptop_check.py publishes the same topics at ~15 Hz: pause while it does.
    laptop = dict(time=-math.inf)
    node.create_subscription(String, na.LAPTOP_TOPIC, lambda m: laptop.update(time=monotonic()), 5)
    s = dict(infos={}, frames={}, last=None, rect=None, geometry=None, checker=None, busy_check=-math.inf,
             busy=False, next=0.)

    def on_info(side, m):
        if side not in s['infos']:
            s['infos'][side] = dict(k=list(m.k), d=list(m.d), r=list(m.r), p=list(m.p), size=(m.width, m.height))

    def on_image(side, m):
        s['frames'][side] = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m)

    for side in ('left', 'right'):
        node.create_subscription(CameraInfo, '/stereo/%s/camera_info' % side,
                                 lambda m, side=side: on_info(side, m), qos_profile_sensor_data)
        node.create_subscription(CompressedImage, '/stereo/%s/image_raw/compressed' % side,
                                 lambda m, side=side: on_image(side, m), qos_profile_sensor_data)
    node.get_logger().info('nano_depth: /stereo/depth, /nano/obstacle_scan at <= %.1f Hz' % args.rate)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.05)
        now = monotonic()
        if now - s['busy_check'] > 2.:
            s['busy'], s['busy_check'] = autonomy_running(), now
        if now - laptop['time'] < 3.:
            continue
        if s['busy'] or now < s['next'] or {'left', 'right'} - set(s['frames']) or {'left', 'right'} - set(s['infos']):
            continue
        (tl, left), (tr, right) = s['frames']['left'], s['frames']['right']
        if abs(tl - tr) > .04 or s['last'] == (tl, tr):
            continue
        s['last'], s['next'] = (tl, tr), now + 1. / args.rate
        if s['rect'] is None:
            s['rect'] = na.Rectifier(cv2, s['infos'], s['infos']['left']['size'])
            s['geometry'] = so.stereo_geometry(s['infos']['left']['p'], s['infos']['right']['p'], np.eye(3).ravel())
            s['checker'] = so.StereoObstacle(s['geometry'], args.camera_height, args.camera_pitch)
        try:
            gl = s['rect']('left', cv2.imdecode(np.frombuffer(left.data, np.uint8), cv2.IMREAD_GRAYSCALE))
            gr = s['rect']('right', cv2.imdecode(np.frombuffer(right.data, np.uint8), cv2.IMREAD_GRAYSCALE))
            disparity = s['checker'].filtered_disparity(gl, gr)
            xyz, _, _ = so.points_from_disparity(disparity, s['geometry'])
            a = na.assess(xyz, args.camera_height, s['geometry']['baseline'] / 2, .5, args.camera_pitch)
            for pub, msg in zip(pubs, na.depth_messages(disparity, s['geometry'], a.get('depth_xz'),
                                                         left.header.stamp, Image, CameraInfo, LaserScan)):
                pub.publish(msg)
            jpg = CompressedImage()
            jpg.header.stamp, jpg.header.frame_id, jpg.format = left.header.stamp, 'stereo_left', 'jpeg'
            jpg.data = na.depth_color_jpeg(cv2, disparity, s['geometry'])
            color_pub.publish(jpg)
        except Exception as error:   # an odd frame: skip it
            node.get_logger().warn('depth: %r' % error)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
