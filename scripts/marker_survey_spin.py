#!/usr/bin/env python3
"""Run ON THE NANO (container): turn in place a full circle in steps, standing still between
them, for the marker survey (nano_localizer.py --trust 26,27 logs where every marker it sees
stands). The robot does not leave the spot. Always stops and disables the motors at the end.

  python3 /config/marker_survey_spin.py [--step-deg 25] [--pause 2.0] [--turns 1]
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import SetBool

MAX_PULSE_S = 1.5      # a step that has not turned by then: stop (stuck, no IMU)
MAX_TOTAL_S = 150.


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step-deg', type=float, default=25.)
    ap.add_argument('--pause', type=float, default=2.)
    ap.add_argument('--turns', type=float, default=1.)
    ap.add_argument('--right', action='store_true', help='turn clockwise')
    args = ap.parse_args()
    if not 10 <= args.step_deg <= 60 or not 0 < args.turns <= 2:
        raise SystemExit('--step-deg 10-60, --turns up to 2')
    rclpy.init()
    node = rclpy.create_node('marker_survey_spin')
    cmd = node.create_publisher(Twist, '/cmd_vel', 1)
    enable = node.create_client(SetBool, '/jetbot/enable')
    s = dict(t=None, yaw=0.)

    def on_imu(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if s['t'] is not None:
            s['yaw'] += m.angular_velocity.z * min(max(t - s['t'], 0.), .1)
        s['t'] = t

    node.create_subscription(Imu, '/nano/imu', on_imu, qos_profile_sensor_data)

    def call(value):
        if not enable.wait_for_service(timeout_sec=3):
            raise RuntimeError('no /jetbot/enable')
        f = enable.call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(node, f, timeout_sec=3)
        return f.done() and f.result().success

    def spin(seconds, twist=None, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not (until and until()):
            if twist is not None:
                cmd.publish(twist)
            rclpy.spin_once(node, timeout_sec=.02)

    start = time.monotonic()
    try:
        spin(2.)
        if s['t'] is None:
            raise RuntimeError('no /nano/imu')
        if not call(True):
            raise RuntimeError('enable failed')
        sign = -1. if args.right else 1.
        go = Twist()
        go.angular.z = .5 * sign
        goal = math.radians(360. * args.turns)
        step = 0
        while abs(s['yaw']) < goal - math.radians(5) and time.monotonic() - start < MAX_TOTAL_S:
            step += 1
            target = min(step * math.radians(args.step_deg), goal)
            spin(MAX_PULSE_S, go, until=lambda: abs(s['yaw']) >= target - math.radians(3))
            spin(args.pause, Twist())
            print('step %d: %.0f deg' % (step, math.degrees(abs(s['yaw']))), flush=True)
    finally:
        for _ in range(5):
            cmd.publish(Twist())
            rclpy.spin_once(node, timeout_sec=.02)
        try:
            call(False)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
