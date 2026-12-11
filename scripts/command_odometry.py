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


def relative(a, b):
    """Pose b expressed in the frame of pose a: (dx, dy, dyaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))


def apply(pose, delta):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * delta[0] - s * delta[1], pose[1] + s * delta[0] + c * delta[1],
            math.atan2(math.sin(pose[2] + delta[2]), math.cos(pose[2] + delta[2])))


def gate_delta(motion, delta, lever_arm=.06, slack=.005):
    """Keep only the part of a visual-odometry step that the motor state allows.

    stop     : no motion at all (the 2.7 m slide in front of a white panel was this case)
    left/right: rotation in the commanded direction only; translation limited to the
                arc the camera (lever_arm from the turning centre) can travel
    forward/backward: no sideways slip, no motion against the commanded direction
    """
    dx, dy, dyaw = delta
    if motion == 'stop':
        return 0., 0., 0.
    if motion in ('left', 'right'):
        dyaw = max(dyaw, 0.) if motion == 'left' else min(dyaw, 0.)
        limit = lever_arm * abs(dyaw) + slack
        norm = math.hypot(dx, dy)
        if norm > limit:
            dx, dy = dx * limit / norm, dy * limit / norm
        return dx, dy, dyaw
    if motion == 'forward':
        return max(dx, 0.), 0., dyaw
    if motion == 'backward':
        return min(dx, 0.), 0., dyaw
    return delta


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
    parser.add_argument('--gate', metavar='VO_TOPIC',
                        help='also republish this visual odometry on --gate-output with each step limited to '
                             'what the motors were doing (stopped: no motion; turning: rotation only); '
                             'while the visual odometry is lost the command estimate fills the gap')
    parser.add_argument('--gate-output', default='/gated_odom')
    parser.add_argument('--lever-arm', type=float, default=.06,
                        help='camera distance from the turning centre (m), bounds translation while turning')
    args = parser.parse_args()
    rates = dict(forward=args.forward_speed, backward=args.backward_speed,
                 left=args.turn_left_rate, right=args.turn_right_rate)

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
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

    gate = {'last_in': None, 'pose': (0., 0., 0.), 'at': None, 'lost': 0}
    gate_pub = node.create_publisher(Odometry, args.gate_output, 10) if args.gate else None

    def on_visual(message):
        now = monotonic()
        lost = message.pose.covariance[0] >= 9999 or not any(message.pose.covariance)
        if lost:
            # visual odometry lost: carry on with the command estimate
            if gate['at'] is not None:
                v, w = velocity(state['motion'], rates)
                gate['pose'] = integrate(gate['pose'], v, w, min(now - gate['at'], MAX_STEP_S))
            gate['last_in'] = None      # the next good frame restarts from a new origin
            gate['lost'] += 1
        else:
            current = planar(message)
            if gate['last_in'] is not None:
                step = gate_delta(state['motion'], relative(gate['last_in'], current), args.lever_arm)
                gate['pose'] = apply(gate['pose'], step)
            gate['last_in'] = current
        gate['at'] = now
        out = Odometry()
        out.header = message.header
        out.header.frame_id = args.gate_output.strip('/').replace('/', '_')
        out.child_frame_id = message.child_frame_id or args.child_frame
        x, y, yaw = gate['pose']
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.position.z = message.pose.pose.position.z
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = list(message.pose.covariance)
        if lost:
            cov = [0.] * 36
            cov[0] = cov[7] = .1 ** 2
            cov[14] = cov[21] = cov[28] = 1e-3
            cov[35] = math.radians(15) ** 2
        out.pose.covariance = cov
        out.twist = message.twist
        gate_pub.publish(out)

    node.create_subscription(String, '/jetbot/status', on_status, 10)
    if args.gate:
        node.create_subscription(Odometry, args.gate, on_visual, qos_profile_sensor_data)
    if args.calibrate:
        node.create_subscription(Odometry, args.reference, on_reference, qos_profile_sensor_data)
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
