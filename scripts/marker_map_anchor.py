#!/usr/bin/env python3
"""Anchor the map frame to the ArUco marker fixes.

scripts/marker_relocalize.py sends each stable marker fix as /initialpose: the pose
of the robot base (stereo_camera_link) in the fixed map. AMCL publishes the
map -> partition_odom transform only after it has matched a wall scan, so with no
wall in range the map frame is missing (and AMCL ignores the fix). This node
takes the latest marker fix (an /initialpose, or an 'amcl_agrees' report on
/marker_relocalize/status when AMCL already matched it), finds where odometry had the base at that moment and
publishes

    map -> partition_odom = (map <- base at the fix) * inverse(partition_odom <- base)

continuously, so the current position is always expressed in the marker-corrected
map frame. Between fixes it holds the last correction and odometry carries the
pose. Run it with AMCL's tf_broadcast set to false (two publishers of the same
transform would fight); AMCL keeps estimating and its pose still reaches RTAB-Map.
"""

import argparse
import math


def planar(x, y, yaw):
    return (float(x), float(y), float(yaw))


def compose(a, b):
    """a * b for planar transforms (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def anchor(map_base, odom_base):
    """map <- odom from the base pose in both frames."""
    return compose(map_base, inverse(odom_base))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--odom-frame', default='partition_odom')
    parser.add_argument('--base-frame', default='stereo_camera_link')
    parser.add_argument('--rate', type=float, default=20.)
    args = parser.parse_args()

    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    import json
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformBroadcaster, TransformListener

    rclpy.init()
    node = rclpy.create_node('marker_map_anchor')
    buffer = Buffer(cache_time=Duration(seconds=30))
    TransformListener(buffer, node)
    broadcaster = TransformBroadcaster(node)
    state = {'anchor': None, 'fixes': 0}

    def odom_base(stamp):
        for when in (Time.from_msg(stamp), Time()):
            try:
                t = buffer.lookup_transform(args.odom_frame, args.base_frame, when,
                                            timeout=Duration(seconds=0.2))
                return planar(t.transform.translation.x, t.transform.translation.y,
                              yaw_of(t.transform.rotation))
            except Exception:  # noqa: BLE001 - fall back to the latest transform
                continue
        return None

    def on_fix(message):
        if message.header.frame_id != args.map_frame:
            return
        ob = odom_base(message.header.stamp)
        if ob is None:
            node.get_logger().warn('marker fix ignored: no odometry transform')
            return
        p = message.pose.pose
        state['anchor'] = anchor(planar(p.position.x, p.position.y, yaw_of(p.orientation)), ob)
        state['fixes'] += 1
        if state['fixes'] == 1 or state['fixes'] % 20 == 0:
            a = state['anchor']
            node.get_logger().info(
                f"fix {state['fixes']}: {args.map_frame}->{args.odom_frame} "
                f"x={a[0]:.3f} y={a[1]:.3f} yaw={math.degrees(a[2]):.1f}")

    def on_status(message):
        # marker_relocalize.py sends no /initialpose while AMCL already agrees with the
        # marker; that fix still anchors the map frame (AMCL no longer broadcasts it).
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(report, dict) or report.get('event') != 'amcl_agrees' or len(report.get('fix') or []) != 3:
            return
        ob = odom_base(node.get_clock().now().to_msg())
        if ob is None:
            return
        x, y, yaw_deg = (float(v) for v in report['fix'])
        state['anchor'] = anchor((x, y, math.radians(yaw_deg)), ob)
        state['fixes'] += 1
        if state['fixes'] == 1 or state['fixes'] % 20 == 0:
            a = state['anchor']
            node.get_logger().info(
                f"fix {state['fixes']} (amcl_agrees): {args.map_frame}->{args.odom_frame} "
                f"x={a[0]:.3f} y={a[1]:.3f} yaw={math.degrees(a[2]):.1f}")

    def tick():
        a = state['anchor']
        if a is None:
            return
        t = TransformStamped()
        t.header.stamp = (node.get_clock().now() + Duration(seconds=0.1)).to_msg()
        t.header.frame_id = args.map_frame
        t.child_frame_id = args.odom_frame
        t.transform.translation.x, t.transform.translation.y = a[0], a[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(a[2] / 2), math.cos(a[2] / 2)
        broadcaster.sendTransform(t)

    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', on_fix, 10)
    node.create_subscription(String, '/marker_relocalize/status', on_status, 10)
    node.create_timer(1. / args.rate, tick)
    node.get_logger().info(f'/initialpose (marker fixes) -> TF {args.map_frame}->{args.odom_frame}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
