"""Pair wall scans with odometry frames for RTAB-Map.

The boundary wall detector publishes a scan only for some frames (and none
while no white partition is in view). RTAB-Map synchronizes images, odometry
and scan, so a missing scan would also stop map updates. This relay publishes
the real wall scan when one with the same stamp arrives in time. While walls
are being detected, frames without a scan are skipped, so RTAB-Map (which
takes about one frame per second) keeps the frames that carry walls; after
NO_WALL_S without any wall it sends empty scans (all ranges +inf) instead.
"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .wall_scan import ANGLE_MIN, ANGLE_STEP, BEAM_COUNT, RANGE_MAX, RANGE_MIN

WAIT_S = .4           # wall detection runs after odometry; wait this long for it
NO_WALL_S = 1.5       # no wall scan for this long: send empty scans so mapping goes on


def stamp_key(header):
    return header.stamp.sec, header.stamp.nanosec


def main():
    rclpy.init()
    node = rclpy.create_node('wall_scan_sync')
    odom_topic = node.declare_parameter('odom_topic', '/stereo/odom').value
    scan_in = node.declare_parameter('scan_in', '/mapping/wall_scan').value
    scan_out = node.declare_parameter('scan_out', '/mapping/wall_scan_sync').value
    publisher = node.create_publisher(LaserScan, scan_out, qos_profile_sensor_data)
    pending = {}      # stamp -> (header, received monotonic)
    counts = {'real': 0, 'empty': 0, 'skipped': 0}
    last_real = [-math.inf]

    def empty(header):
        scan = LaserScan()
        scan.header = header
        scan.header.frame_id = 'stereo_camera_link'
        scan.angle_min = ANGLE_MIN
        scan.angle_increment = ANGLE_STEP
        scan.angle_max = ANGLE_MIN + (BEAM_COUNT - 1) * ANGLE_STEP
        scan.range_min = RANGE_MIN
        scan.range_max = RANGE_MAX
        scan.ranges = [math.inf] * BEAM_COUNT
        return scan

    def on_odom(msg):
        pending[stamp_key(msg.header)] = (msg.header, time.monotonic())

    def on_scan(msg):
        if pending.pop(stamp_key(msg.header), None) is not None:
            publisher.publish(msg)
            counts['real'] += 1
            last_real[0] = time.monotonic()

    def flush():
        now = time.monotonic()
        for key in sorted(pending):
            header, received = pending[key]
            if now - received < WAIT_S:
                break
            del pending[key]
            if now - last_real[0] < NO_WALL_S:
                counts['skipped'] += 1
                continue
            publisher.publish(empty(header))
            counts['empty'] += 1

    last_log = [time.monotonic()]

    def report():
        if time.monotonic() - last_log[0] >= 10:
            last_log[0] = time.monotonic()
            node.get_logger().info(f"wall scans to RTAB-Map: real={counts['real']} empty={counts['empty']} skipped={counts['skipped']}")

    node.create_subscription(Odometry, odom_topic, on_odom, qos_profile_sensor_data)
    node.create_subscription(LaserScan, scan_in, on_scan, qos_profile_sensor_data)
    node.create_timer(.02, flush)
    node.create_timer(1., report)
    node.get_logger().info(f'{scan_in} -> {scan_out}, stamped like {odom_topic}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
