#!/usr/bin/env python3
"""Run ON THE NANO (container): one full in-place turn between two fixes of a marker,
to compare the IMU heading with the marker (and the motor-rate estimate).

Needs nano_localizer (with /nano/imu) running. Waits until the localizer has a fix of
--marker while still, then turns in --pulse-s pulses (angular --angular) with --settle-s
pauses until a new fix of the same marker after at least --min-pulses, or --max-pulses.
Dry run unless --execute. Motors are disabled at the end.

Read the result from the localizer's marker_fix records (predicted_yaw_deg = IMU
heading before the fix, motion_s = motor-state seconds):
    python3 imu_turn_test.py --analyse ~/nano_pose_logs/nano-pose-*.jsonl
"""

import argparse
import json
from time import monotonic

TURN_LEFT_RATE, TURN_RIGHT_RATE = 88., 89.7     # deg/s, localizer run.sh calibration


def wrap(deg):
    return (deg + 180.) % 360. - 180.


def analyse(path, left_rate=TURN_LEFT_RATE, right_rate=TURN_RIGHT_RATE):
    fixes = [r for r in map(json.loads, open(path)) if r.get('event') == 'marker_fix']
    rows = []
    for prev, cur in zip(fixes, fixes[1:]):
        m = cur.get('motion_s') or {}
        if not m.get('left') and not m.get('right'):
            continue
        motor_turn = m.get('left', 0.) * left_rate - m.get('right', 0.) * right_rate
        rows.append(dict(time=cur['time_utc'], marker=(prev['marker_id'], cur['marker_id']),
                         imu_turn_deg=cur.get('imu_turn_deg'), motor_turn_deg=round(motor_turn, 1),
                         imu_error_deg=None if cur.get('predicted_yaw_deg') is None or cur.get('imu_turn_deg') is None
                         else round(wrap(cur['predicted_yaw_deg'] - cur['yaw_deg']), 1),
                         motor_error_deg=round(wrap(prev['yaw_deg'] + motor_turn - cur['yaw_deg']), 1)))
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--analyse', metavar='LOG')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--marker', type=int, default=24)
    p.add_argument('--direction', choices=('left', 'right'), default='left')
    p.add_argument('--angular', type=float, default=.5)
    p.add_argument('--pulse-s', type=float, default=.35)
    p.add_argument('--settle-s', type=float, default=1.6)
    p.add_argument('--min-pulses', type=int, default=8)
    p.add_argument('--max-pulses', type=int, default=16)
    p.add_argument('--min-battery', type=float, default=10.7)
    a = p.parse_args()
    if a.analyse:
        for row in analyse(a.analyse):
            print(json.dumps(row))
        return

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    rclpy.init()
    n = rclpy.create_node('imu_turn_test')
    pub = n.create_publisher(Twist, '/cmd_vel', 1)
    enable = n.create_client(SetBool, '/jetbot/enable')
    s = dict(pose=None, pose_t=0., status=None, status_t=0.)

    def on_pose(m):
        s['pose'], s['pose_t'] = json.loads(m.data), monotonic()

    def on_status(m):
        s['status'], s['status_t'] = json.loads(m.data), monotonic()
    n.create_subscription(String, '/nano/pose_json', on_pose, 10)
    n.create_subscription(String, '/jetbot/status', on_status, 10)

    def spin(seconds, twist=None):
        end = monotonic() + seconds
        while monotonic() < end:
            if twist is not None:
                pub.publish(twist)
            rclpy.spin_once(n, timeout_sec=.05)
            now = monotonic()
            if s['status'] is None or now - s['status_t'] > 1. or now - s['pose_t'] > 1.:
                raise RuntimeError('status or pose stale')
            v = s['status'].get('battery_voltage')
            if v is not None and v < a.min_battery:
                raise RuntimeError('battery %.2f V' % v)

    def has_fix():
        q = s['pose'] or {}
        return q.get('marker_id') == a.marker and q.get('source') == 'marker'

    def say(**kw):
        print(json.dumps(kw), flush=True)

    enabled, reason, pulses = False, 'done', 0
    try:
        end = monotonic() + 5
        while monotonic() < end and (s['status'] is None or s['pose'] is None):
            rclpy.spin_once(n, timeout_sec=.1)
        spin(.5)
        if not has_fix():
            raise RuntimeError('no fix of marker %d (pose %s)' % (a.marker, s['pose']))
        start = dict(s['pose'])
        say(event='start', pose=start, execute=a.execute)
        if not a.execute:
            return
        if s['status'].get('enabled'):
            raise RuntimeError('motors already enabled by something else')
        if not enable.wait_for_service(timeout_sec=3):
            raise RuntimeError('no /jetbot/enable')
        f = enable.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        if not (f.done() and f.result().success):
            raise RuntimeError('enable failed')
        enabled = True
        turn = Twist()
        turn.angular.z = a.angular if a.direction == 'left' else -a.angular
        while pulses < a.max_pulses:
            spin(a.pulse_s, turn)
            pulses += 1
            pub.publish(Twist())
            seen_since = s['pose'].get('since_marker_s')
            spin(a.settle_s)
            q = s['pose']
            say(event='pulse', n=pulses, yaw_deg=q.get('yaw_deg'), source=q.get('source'), marker=q.get('marker_id'))
            if pulses >= a.min_pulses and has_fix() and q.get('since_marker_s', 99) < a.settle_s + .5 \
                    and seen_since is not None and q['since_marker_s'] < seen_since:
                say(event='refix', pose=q)
                break
        else:
            reason = 'max_pulses'
    except KeyboardInterrupt:
        reason = 'interrupted'
    except Exception as e:
        reason = 'error %s' % e
    finally:
        try:
            pub.publish(Twist())
            if enabled:
                f = enable.call_async(SetBool.Request(data=False))
                rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        except Exception as e:
            reason += ' (stop: %s)' % e
        say(event='stop', reason=reason, pulses=pulses)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
