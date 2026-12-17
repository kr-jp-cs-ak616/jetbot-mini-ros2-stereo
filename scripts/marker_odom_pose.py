#!/usr/bin/env python3
"""Carry the last marker fix forward with stereo visual odometry.

AMCL only updates when /partition/wall_scan arrives, so between ArUco fixes it
freezes when no partition is detected. This node keeps its own map pose:

    map_pose = anchor_map_pose ⊕ (odom_at_anchor⁻¹ ⊕ odom_now)

The anchor is every /initialpose message (from explore_localize.py or RViz
"2D Pose Estimate"). Odometry is /partition/odom (stereo_camera_link in
partition_odom). It publishes /marker_odom/pose (PoseWithCovarianceStamped,
frame map) and never publishes TF, so it cannot conflict with AMCL.

When visual odometry is invalid (tracking lost or a jump), the pose is held
and marked stale until the next valid odometry message and is re-anchored on
the next fix; position uncertainty grows with distance travelled since the fix.
"""

from collections import deque
import math

ODOM_MATCH_TOLERANCE_S = .25
MAX_ODOM_JUMP_M = .15          # per message; larger steps mean a lost/reset tracker
MAX_ODOM_COVARIANCE = .25      # same validity threshold as boundary_node
DRIFT_PER_METER = .10          # assumed 1σ growth: 10 cm per metre travelled


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b):
    """a ⊕ b for planar poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def carry(anchor_map, odom_at_anchor, odom_now):
    return compose(anchor_map, compose(inverse(odom_at_anchor), odom_now))


def nearest(history, stamp):
    """Closest (stamp, pose) to stamp within tolerance, or None."""
    best = min(history, key=lambda item: abs(item[0] - stamp), default=None)
    if best is None or abs(best[0] - stamp) > ODOM_MATCH_TOLERANCE_S:
        return None
    return best


class Tracker:
    """ROS-free state machine, so it can be unit tested."""

    def __init__(self):
        self.history = deque(maxlen=200)
        self.anchor = None          # (map_pose, odom_pose, anchor_std_m)
        self.last_odom = None
        self.valid = False
        self.travelled = 0.

    def on_odom(self, stamp, pose, covariance_xx):
        ok = 0 <= covariance_xx < MAX_ODOM_COVARIANCE and all(map(math.isfinite, pose))
        if ok and self.last_odom is not None:
            step = math.hypot(pose[0] - self.last_odom[0], pose[1] - self.last_odom[1])
            if step > MAX_ODOM_JUMP_M:
                ok = False
            else:
                self.travelled += step
        if not ok:
            # The odometry frame may have been reset; the anchor no longer applies.
            self.valid = False
            self.history.clear()
            self.last_odom = None
            return None
        self.last_odom = pose
        self.history.append((stamp, pose))
        if self.anchor is None:
            return None
        self.valid = True
        return self.current()

    def on_anchor(self, stamp, map_pose, std_m):
        match = nearest(self.history, stamp) or (self.history[-1] if self.history else None)
        if match is None:
            return False
        self.anchor = (map_pose, match[1], std_m)
        self.travelled = 0.
        self.valid = True
        return True

    def current(self):
        if self.anchor is None or self.last_odom is None:
            return None
        map_pose, odom_anchor, std = self.anchor
        pose = carry(map_pose, odom_anchor, self.last_odom)
        return pose, math.hypot(std, DRIFT_PER_METER * self.travelled)


def main():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    import json

    def planar(p):
        q = p.orientation
        return (p.position.x, p.position.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def seconds(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    rclpy.init()
    node = rclpy.create_node('marker_odom_pose')
    tracker = Tracker()
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/marker_odom/pose', 10)
    status = node.create_publisher(String, '/marker_odom/status', 10)

    def publish(result, header):
        (x, y, yaw), std = result
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = header.stamp
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.] * 36
        cov[0] = cov[7] = std ** 2
        cov[35] = math.radians(10) ** 2
        msg.pose.covariance = cov
        publisher.publish(msg)

    def on_odom(msg):
        was_valid = tracker.valid
        result = tracker.on_odom(seconds(msg.header), planar(msg.pose.pose), msg.pose.covariance[0])
        if result is not None:
            publish(result, msg.header)
        if was_valid and not tracker.valid:
            status.publish(String(data=json.dumps({'state': 'odometry_lost_waiting_for_marker'})))
            node.get_logger().warn('Visual odometry lost; holding until the next marker fix.')

    def on_initial(msg):
        std = math.sqrt(max(msg.pose.covariance[0], 0.)) or .05
        if tracker.on_anchor(seconds(msg.header), planar(msg.pose.pose), std):
            status.publish(String(data=json.dumps({'state': 'anchored', 'std_m': round(std, 3)})))
            result = tracker.current()
            if result is not None:
                publish(result, msg.header)
        else:
            node.get_logger().warn('Marker fix received but no valid visual odometry to attach it to.')

    node.create_subscription(Odometry, '/partition/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', on_initial, 10)
    node.get_logger().info('Publishing /marker_odom/pose: last marker fix carried by visual odometry.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
