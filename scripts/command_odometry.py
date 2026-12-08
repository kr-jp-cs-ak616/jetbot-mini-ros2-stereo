#!/usr/bin/env python3
"""Rough odometry from what the motors are told to do (no wheel encoders).

The JetBot Mini always drives at full PWM, so the motor state alone says
whether it is going forward, backward, turning left or right, and at roughly
constant speed. /jetbot/status reports the PWM actually applied ([left,
right]); each state is integrated with a calibrated speed:

  both > 0 : forward  at --forward-speed  (m/s)
  both < 0 : backward at --backward-speed (m/s)
  left < 0 < right : turn left  (CCW) at --turn-left-rate  (deg/s)
  left > 0 > right : turn right (CW)  at --turn-right-rate (deg/s)
  otherwise : stopped

Published as nav_msgs/Odometry on /command_odom (frame command_odom, child
stereo_camera_link). With --publish-tf it also broadcasts command_odom ->
--child-frame so RTAB-Map's stereo odometry can use it as a motion guess
(guess_frame_id), which helps when the camera sees only a white panel or
turns quickly. Errors accumulate (battery voltage, slip), so it is a hint and
a stop-gap between markers, not a position source on its own.

--calibrate listens instead: while you tap A/D or W/S in front of texture it
compares each motor state with the visual odometry (--reference, default
/partition/odom) and prints the measured speeds to use as defaults.
"""

import argparse
import json
import math
from time import monotonic

MAX_STEP_S = .3      # never integrate across a status gap longer than this


def motion_state(pwm):
    """'forward' | 'backward' | 'left' | 'right' | 'stop' from applied [left, right] PWM."""
    try:
        left, right = (float(v) for v in pwm)
    except (TypeError, ValueError):
        return 'stop'
    if left > 0 and right > 0:
        return 'forward'
    if left < 0 and right < 0:
        return 'backward'
    if left < 0 < right:
        return 'left'
    if left > 0 > right:
        return 'right'
    return 'stop'


def velocity(state, rates):
    """(v m/s, w rad/s) in the robot frame for one motion state."""
    return {
        'forward': (rates['forward'], 0.),
        'backward': (-rates['backward'], 0.),
        'left': (0., math.radians(rates['left'])),
        'right': (0., -math.radians(rates['right'])),
    }.get(state, (0., 0.))


def integrate(pose, v, w, dt):
    """Advance planar pose (x, y, yaw) by v, w for dt seconds (exact arc)."""
    x, y, yaw = pose
    if abs(w) < 1e-9:
        return x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw
    new_yaw = yaw + w * dt
    if abs(v) < 1e-9:
        return x, y, math.atan2(math.sin(new_yaw), math.cos(new_yaw))
    r = v / w
    return (x + r * (math.sin(new_yaw) - math.sin(yaw)), y - r * (math.cos(new_yaw) - math.cos(yaw)),
            math.atan2(math.sin(new_yaw), math.cos(new_yaw)))


class Calibration:
    """Accumulate reference odometry motion per motor state."""

    def __init__(self):
        self.totals = {s: dict(time=0., distance=0., angle=0.) for s in ('forward', 'backward', 'left', 'right')}

    def add(self, state, dt, start, end):
        if state not in self.totals or dt <= 0:
            return
        t = self.totals[state]
        t['time'] += dt
        t['distance'] += math.hypot(end[0] - start[0], end[1] - start[1])
        t['angle'] += abs(math.atan2(math.sin(end[2] - start[2]), math.cos(end[2] - start[2])))

    def result(self):
        out = {}
        for state, t in self.totals.items():
            if t['time'] < 1.:
                continue
            if state in ('forward', 'backward'):
                out[state] = round(t['distance'] / t['time'], 4)
            else:
                out[state] = round(math.degrees(t['angle'] / t['time']), 1)
        return out


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--forward-speed', type=float, default=.12, help='m/s at full PWM (calibrate!)')
    parser.add_argument('--backward-speed', type=float, default=.12, help='m/s at full PWM (calibrate!)')
    parser.add_argument('--turn-left-rate', type=float, default=90., help='deg/s at full PWM (calibrate!)')
    parser.add_argument('--turn-right-rate', type=float, default=90., help='deg/s at full PWM (calibrate!)')
    parser.add_argument('--child-frame', default='stereo_camera_link')
    parser.add_argument('--odom-frame', default='command_odom')
    parser.add_argument('--publish-tf', action='store_true', help='broadcast odom-frame -> child-frame')
    parser.add_argument('--calibrate', action='store_true', help='measure speeds against --reference')
    parser.add_argument('--reference', default='/partition/odom', help='visual odometry topic for --calibrate')
    args = parser.parse_args()
    rates = dict(forward=args.forward_speed, backward=args.backward_speed,
                 left=args.turn_left_rate, right=args.turn_right_rate)

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('jetbot_command_odometry')
    state = {'pose': (0., 0., 0.), 'motion': 'stop', 'at': None, 'ref': None, 'ref_at_change': None}
    calibration = Calibration()
    publisher = node.create_publisher(Odometry, '/command_odom', 10)
    broadcaster = None
    if args.publish_tf:
        import tf2_ros
        broadcaster = tf2_ros.TransformBroadcaster(node)

    def planar(message):
        p = message.pose.pose
        q = p.orientation
        return (p.position.x, p.position.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def publish(stamp, v, w):
        x, y, yaw = state['pose']
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, args.odom_frame
        odom.child_frame_id = args.child_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
        odom.pose.covariance[0] = odom.pose.covariance[7] = .05 ** 2
        odom.pose.covariance[35] = math.radians(10) ** 2
        publisher.publish(odom)
        if broadcaster:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = args.child_frame
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation = odom.pose.pose.orientation
            broadcaster.sendTransform(tf)

    def on_status(message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(report, dict):
            return
        now = monotonic()
        motion = motion_state(report.get('pwm')) if report.get('enabled', True) else 'stop'
        if state['at'] is not None:
            dt = min(now - state['at'], MAX_STEP_S)
            v, w = velocity(state['motion'], rates)
            state['pose'] = integrate(state['pose'], v, w, dt)
        if args.calibrate and motion != state['motion']:
            if state['ref'] is not None and state['ref_at_change'] is not None:
                start_pose, start_time = state['ref_at_change']
                calibration.add(state['motion'], now - start_time, start_pose, state['ref'])
                node.get_logger().info(f'측정값 {json.dumps(calibration.result(), ensure_ascii=False)}')
            state['ref_at_change'] = (state['ref'], now) if state['ref'] is not None else None
        state['motion'], state['at'] = motion, now
        v, w = velocity(motion, rates)
        publish(node.get_clock().now().to_msg(), v, w)

    def on_reference(message):
        state['ref'] = planar(message)

    node.create_subscription(String, '/jetbot/status', on_status, 10)
    if args.calibrate:
        node.create_subscription(Odometry, args.reference, on_reference, 10)
        node.get_logger().info('보정 모드: 무늬 있는 곳에서 A/D, W/S를 1~2초씩 눌러 주세요. Ctrl+C로 결과 출력.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if args.calibrate:
            print(json.dumps({'measured': calibration.result(),
                              'units': {'forward': 'm/s', 'backward': 'm/s', 'left': 'deg/s', 'right': 'deg/s'}},
                             ensure_ascii=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
