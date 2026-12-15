#!/usr/bin/env python3
"""Compare the CPU (OpenCV SGBM) and Nano GPU (VPI) disparity on live stereo pairs (no motors).

Inside the jetbot-mini-ros2 container, with docker/gpu_stereo/gpu_stereo_server.py on the host:
  python3 gpu_stereo_compare.py --pairs 5
Prints per pair: time, valid-pixel share and the corridor check of each, and the disparity gap.
"""
import argparse
import time

import numpy as np

import stereo_obstacle as so


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pairs', type=int, default=5)
    ap.add_argument('--distance', type=float, default=.5)
    a = ap.parse_args()
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from nano_autonomy import Rectifier
    rclpy.init()
    node = rclpy.create_node('gpu_stereo_compare')
    frames, infos = {}, {}
    for side in ('left', 'right'):
        node.create_subscription(CameraInfo, '/stereo/%s/camera_info' % side, lambda m, s=side: infos.__setitem__(
            s, dict(k=list(m.k), d=list(m.d), r=list(m.r), p=list(m.p), size=(m.width, m.height))), qos_profile_sensor_data)
        node.create_subscription(CompressedImage, '/stereo/%s/image_raw/compressed' % side, lambda m, s=side: frames.__setitem__(
            s, (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m)), qos_profile_sensor_data)
    end = time.monotonic() + 15
    while time.monotonic() < end and not ({'left', 'right'} <= set(infos) and {'left', 'right'} <= set(frames)):
        rclpy.spin_once(node, timeout_sec=.1)
    rect = Rectifier(cv2, infos, infos['left']['size'])
    geom = so.stereo_geometry(infos['left']['p'], infos['right']['p'], np.eye(3).ravel())
    cpu = so.StereoObstacle(geom, .103)
    gpu = so.StereoObstacle(geom, .103, use_gpu=True)

    def newest():
        while True:
            rclpy.spin_once(node, timeout_sec=.05)
            (tl, ml), (tr, mr) = frames['left'], frames['right']
            if abs(tl - tr) <= .04:
                return [rect(side, cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE))
                        for side, m in (('left', ml), ('right', mr))]
    for i in range(a.pairs):
        t = time.monotonic() + .6
        while time.monotonic() < t:
            rclpy.spin_once(node, timeout_sec=.05)
        grays = newest()
        row = []
        disp = {}
        for name, c in (('cpu', cpu), ('gpu', gpu)):
            t0 = time.monotonic()
            d = c.disparity(*grays)
            ms = (time.monotonic() - t0) * 1000
            r = c.check(*grays, a.distance)
            if i == 0:
                np.save('/tmp/disp_%s.npy' % name, d)
                cv2.imwrite('/tmp/left0.png', grays[0])
            disp[name] = d
            row.append('%s %s %4.0f ms valid %.2f -> %s %s' % (
                name, getattr(c.matcher, 'used', 'cpu'), ms, np.isfinite(d).mean(), r.get('state'),
                None if r.get('clearance_m') is None else round(r['clearance_m'], 2)))
        both = np.isfinite(disp['cpu']) & np.isfinite(disp['gpu'])
        gap = np.median(np.abs(disp['cpu'][both] - disp['gpu'][both])) if both.any() else float('nan')
        print('pair %d | %s | %s | median gap %.2f px' % (i, row[0], row[1], gap), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
