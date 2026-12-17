#!/usr/bin/env python3
"""Save the nano's left/right JPEG pairs (stamps within 50 ms) once a second, for labelling.

  ROS_DOMAIN_ID=16 python3 scripts/record_pairs.py captures/floor-model/live 1800
"""
import os
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

out, dur = sys.argv[1], float(sys.argv[2])
os.makedirs(out, exist_ok=True)
rclpy.init()
node = rclpy.create_node('record_pairs')
latest, last, count = {}, [0.], [0]


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def right(m):
    latest['right'] = m


def left(m):
    now = time.time()
    r = latest.get('right')
    if now - last[0] < 1. or r is None or abs(stamp(m) - stamp(r)) > .05:
        return
    last[0] = now
    count[0] += 1
    name = '%s/live-%s-%03d' % (out, time.strftime('%H%M%S'), count[0])
    open(name + '-left.jpg', 'wb').write(bytes(m.data))
    open(name + '-right.jpg', 'wb').write(bytes(r.data))


node.create_subscription(CompressedImage, '/stereo/right/image_raw/compressed', right, qos_profile_sensor_data)
node.create_subscription(CompressedImage, '/stereo/left/image_raw/compressed', left, qos_profile_sensor_data)
end = time.time() + dur
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=.05)
print('pairs', count[0])
