#!/usr/bin/env python3
"""Focus meter for the stereo pair: both live images with a sharpness number (Laplacian variance
of the centre). Turn a lens until its number is highest. Esc closes.
  source /opt/ros/jazzy/setup.bash && source scripts/nano_env.sh
  ROS_DOMAIN_ID=16 python3 scripts/focus_meter.py
"""
import time, cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
rclpy.init(); n = rclpy.create_node('focus_meter'); last = {}
for s in ('left', 'right'):
    n.create_subscription(CompressedImage, '/stereo/%s/image_raw/compressed' % s,
                          lambda m, s=s: last.__setitem__(s, m), qos_profile_sensor_data)
best = {'left': 0, 'right': 0}
end = time.time() + 1200
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=.05)
    if not last: continue
    tiles = []
    for s in ('left', 'right'):
        if s not in last:            # one camera missing (cable): show the other anyway
            img = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(img, '%s: no image (check cable)' % s, (40, 240), 0, 1.0, (0, 0, 255), 2)
            tiles.append(img)
            continue
        img = cv2.imdecode(np.frombuffer(last[s].data, np.uint8), cv2.IMREAD_COLOR)
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        h, w = g.shape
        v = cv2.Laplacian(g[h//4:3*h//4, w//4:3*w//4], cv2.CV_64F).var()
        best[s] = max(best[s], v)
        cv2.rectangle(img, (w//4, h//4), (3*w//4, 3*h//4), (0, 255, 255), 1)
        cv2.rectangle(img, (0, 0), (w, 60), (0, 0, 0), -1)
        cv2.putText(img, '%s focus %.0f (best %.0f)' % (s, v, best[s]), (8, 40), 0, 1.0, (0, 255, 0), 2)
        tiles.append(img)
    cv2.imshow('focus meter: turn the lens for the highest number', np.hstack(tiles))
    if cv2.waitKey(1) == 27: break
