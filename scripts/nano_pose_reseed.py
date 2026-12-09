#!/usr/bin/env python3
"""Bring the laptop localization back from the nano's own pose when stereo tracking is lost.

While the robot drives, the laptop stereo odometry (/partition/odom) often loses
tracking on the plain white partitions and does not recover by itself, so no wall
scans come out (boundary node state 'visual_tracking_invalid') even after the robot
has stopped in front of a wall. The nano keeps its own pose from ArUco markers and
motor commands (scripts/nano_localizer.py, /nano/pose_json). This node:

* when /partition/odom has been invalid for --invalid-s and the motors have been
  stopped for --stop-s, calls /reference_odometry/reset_odom (at most every --retry-s);
* once odometry is valid again and the robot is still stopped, sends the nano pose
  as /initialpose (frame map), but only when the nano pose is recent and certain
  (std_m <= --max-std, i.e. shortly after a nano marker fix). marker_map_anchor.py
  then re-anchors map -> partition_odom, AMCL is reset to the same pose, and
  wall_consolidator.py counts the following scans as position-confirmed
  (event 'initialpose_sent' on /nano_pose_reseed/status).

Never drives.
"""

import argparse
import json
import math
from time import monotonic

ODOM_COVARIANCE_LIMIT = .25   # same validity test as the boundary node


def odom_valid(covariance, orientation):
    q = orientation
    norm = q[0] ** 2 + q[1] ** 2 + q[2] ** 2 + q[3] ** 2
    return bool(.95 < norm < 1.05 and 0 <= covariance[0] < ODOM_COVARIANCE_LIMIT)


def moving(pwm):
    return bool(pwm) and any(abs(v) > 0 for v in pwm)


class ReseedPolicy:
    """Decide when to reset odometry and when to send the nano pose."""

    def __init__(self, invalid_s=2., stop_s=1., retry_s=5., settle_s=.5, max_std=.06, max_age_s=1.):
        self.invalid_s, self.stop_s, self.retry_s = invalid_s, stop_s, retry_s
        self.settle_s, self.max_std, self.max_age_s = settle_s, max_std, max_age_s
        self.invalid_since = None
        self.valid_since = None
        self.stopped_since = None
        self.last_reset = -math.inf
        self.pending_seed = False

    def update(self, now, valid, is_moving, nano, nano_age_s):
        """Return 'reset', ('seed', nano) or None."""
        if is_moving:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now
        if valid:
            self.invalid_since = None
            if self.valid_since is None:
                self.valid_since = now
        else:
            self.valid_since = None
            if self.invalid_since is None:
                self.invalid_since = now
        stopped = self.stopped_since is not None and now - self.stopped_since >= self.stop_s
        if (not valid and stopped and now - self.invalid_since >= self.invalid_s
                and now - self.last_reset >= self.retry_s):
            self.last_reset = now
            self.pending_seed = True
            return 'reset'
        if (self.pending_seed and valid and stopped and now - self.valid_since >= self.settle_s
                and self.nano_usable(nano, nano_age_s)):
            self.pending_seed = False
            return ('seed', nano)
        return None

    def nano_usable(self, nano, age_s):
        return (isinstance(nano, dict) and age_s is not None and age_s <= self.max_age_s
                and all(k in nano for k in ('x_m', 'y_m', 'yaw_deg'))
                and float(nano.get('std_m', math.inf)) <= self.max_std)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--odom', default='/partition/odom')
    parser.add_argument('--reset-service', default='/reference_odometry/reset_odom')
    parser.add_argument('--invalid-s', type=float, default=2.)
    parser.add_argument('--stop-s', type=float, default=1.)
    parser.add_argument('--retry-s', type=float, default=5.)
    parser.add_argument('--max-std', type=float, default=.06, help='max nano pose std (m) to send it')
    args = parser.parse_args()

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from std_srvs.srv import Empty

    rclpy.init()
    node = rclpy.create_node('nano_pose_reseed')
    policy = ReseedPolicy(args.invalid_s, args.stop_s, args.retry_s, max_std=args.max_std)
    state = dict(valid=False, odom_at=None, moving=False, nano=None, nano_at=None)
    reset = node.create_client(Empty, args.reset_service)
    initialpose = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    status = node.create_publisher(String, '/nano_pose_reseed/status', 10)

    def report(event, **fields):
        status.publish(String(data=json.dumps(dict(event=event, **fields))))
        node.get_logger().info(f'{event} {json.dumps(fields)}')

    def on_odom(message):
        p = message.pose.pose.orientation
        state['valid'] = odom_valid(message.pose.covariance, (p.x, p.y, p.z, p.w))
        state['odom_at'] = monotonic()

    def on_status(message):
        try:
            state['moving'] = moving(json.loads(message.data).get('pwm'))
        except (ValueError, AttributeError):
            pass

    def on_nano(message):
        try:
            data = json.loads(message.data)
        except ValueError:
            return
        if isinstance(data, dict) and 'x_m' in data:
            state['nano'], state['nano_at'] = data, monotonic()

    def tick():
        now = monotonic()
        if state['odom_at'] is None or now - state['odom_at'] > 2.:
            return   # localization not running
        age = None if state['nano_at'] is None else now - state['nano_at']
        action = policy.update(now, state['valid'], state['moving'], state['nano'], age)
        if action == 'reset':
            if reset.service_is_ready():
                reset.call_async(Empty.Request())
                report('odom_reset')
            else:
                report('odom_reset_unavailable')
        elif action is not None:
            nano = action[1]
            msg = PoseWithCovarianceStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(nano['x_m']), float(nano['y_m'])
            yaw = math.radians(float(nano['yaw_deg']))
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            cov = [0.] * 36
            cov[0] = cov[7] = max(float(nano['std_m']), .03) ** 2
            cov[35] = math.radians(5) ** 2
            msg.pose.covariance = cov
            initialpose.publish(msg)
            report('initialpose_sent', source='nano', fix=[round(float(nano['x_m']), 3), round(float(nano['y_m']), 3),
                                                            round(float(nano['yaw_deg']), 1)],
                   std_m=nano['std_m'], marker_id=nano.get('marker_id'))

    node.create_subscription(Odometry, args.odom, on_odom, qos_profile_sensor_data)
    node.create_subscription(String, '/jetbot/status', on_status, 10)
    node.create_subscription(String, '/nano/pose_json', on_nano, 10)
    node.create_timer(.2, tick)
    node.get_logger().info('nano pose reseed: resets lost stereo odometry when stopped, then sends the nano pose')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
