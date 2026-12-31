#!/usr/bin/env python3
"""Run ON THE NANO (container, next to nano_autonomy.py): in-place turn pulses that keep
changing direction, to check the turn_stall check against the gear slack of a reversal.

Each pulse is judged twice from the same IMU samples: with the 0.2 s grace before the
2026-12-31 fix and with the grace nano_autonomy.ContactMonitor uses now. Prints one line per
pulse (command, length, peak yaw rate, degrees turned, old/new verdict). Nothing is in front
of the robot, so every verdict should be no stall. Motors are disabled at the end.

    docker exec jetbot-mini-ros2 bash -c 'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=16;
        python3 /config/nano_autonomy/turn_reversal_test.py --execute'
"""
import argparse
import json
import math
import sys
from pathlib import Path
from time import monotonic

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nano_autonomy as na  # noqa: E402

# (command, seconds): reversals at the autonomy's 0.35 s, short ones like 11:43:58 (0.31 s,
# no yaw) and 02:44:02 (0.18 s), and same-way pulses for comparison
PLAN = [('right', .35), ('left', .35), ('right', .31), ('left', .35), ('left', .35), ('right', .35),
        ('right', .18), ('left', .35), ('right', .35), ('left', .18), ('right', .35), ('right', .35),
        ('left', .35), ('right', .35), ('left', .35), ('left', .35)]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--settle-s', type=float, default=1.2)
    p.add_argument('--min-battery', type=float, default=10.7)
    a = p.parse_args()

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    rclpy.init()
    n = rclpy.create_node('turn_reversal_test')
    pub = n.create_publisher(Twist, '/cmd_vel', 1)
    enable = n.create_client(SetBool, '/jetbot/enable')
    new = na.ContactMonitor()
    old = na.ContactMonitor()
    s = dict(status=None, status_t=0., imu_t=0., new=None, old=None, turned=0., last=None)

    def on_status(m):
        s['status'], s['status_t'] = json.loads(m.data), monotonic()

    def on_imu(m):
        now = monotonic()
        acc = (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
        gyro = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        for mon, key in ((new, 'new'), (old, 'old')):
            k = mon.feed(now, acc, gyro)
            if k and s[key] is None:
                s[key] = (k, round(now - mon.since, 2))
        if new.rate is not None and s['last'] is not None and new.command in ('left', 'right'):
            s['turned'] += new.rate * (now - s['last']) * (1 if new.command == 'left' else -1)
        s['last'], s['imu_t'] = now, now
    n.create_subscription(String, '/jetbot/status', on_status, 10)
    n.create_subscription(Imu, '/nano/imu', on_imu, qos_profile_sensor_data)

    def spin(seconds, twist=None):
        end = monotonic() + seconds
        while monotonic() < end:
            if twist is not None:
                pub.publish(twist)
            rclpy.spin_once(n, timeout_sec=.02)
            now = monotonic()
            if s['status'] is None or now - s['status_t'] > 1. or now - s['imu_t'] > .5:
                raise RuntimeError('status or IMU stale')
            v = s['status'].get('battery_voltage')
            if v is not None and v < a.min_battery:
                raise RuntimeError('battery %.2f V' % v)

    def say(**kw):
        print(json.dumps(kw), flush=True)

    enabled, reason = False, 'done'
    try:
        end = monotonic() + 5
        while monotonic() < end and (s['status'] is None or not s['imu_t']):
            rclpy.spin_once(n, timeout_sec=.1)
        spin(1.)
        say(event='start', execute=a.execute, battery_v=s['status'].get('battery_voltage'),
            grace_old=na.CONTACT_GRACE_S, grace_reverse=getattr(na, 'CONTACT_REVERSE_GRACE_S', None))
        if not a.execute:
            return
        if s['status'].get('enabled'):
            raise RuntimeError('motors already enabled by something else')
        if not enable.wait_for_service(timeout_sec=3):
            raise RuntimeError('no /jetbot/enable')
        enabled = True                      # the call may land even if its answer is late
        f = enable.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        if not (f.done() and f.result().success):
            raise RuntimeError('enable failed')
        for i, (command, length) in enumerate(PLAN, 1):
            lin, ang = na.twist_values(command)
            twist = Twist()
            twist.linear.x, twist.angular.z = lin, ang
            now = monotonic()
            reverse = new.last_turn not in (None, command)
            new.start(command, now)
            old.start(command, now)
            old.grace = na.CONTACT_GRACE_S
            s.update(new=None, old=None, turned=0.)
            spin(length, twist)
            pub.publish(Twist())
            peak = round(new.peak['rate_dps'], 1)
            new.start('stop', monotonic())
            old.start('stop', monotonic())
            spin(a.settle_s)
            say(event='pulse', n=i, command=command, s=length, reversal=reverse, peak_dps=peak,
                turned_deg=round(s['turned'], 1), old=s['old'], new=s['new'])
    except KeyboardInterrupt:
        reason = 'interrupted'
    except Exception as e:  # noqa: BLE001
        reason = 'error %s' % e
    finally:
        pub.publish(Twist())
        if enabled:
            f = enable.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        say(event='stop', reason=reason)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
