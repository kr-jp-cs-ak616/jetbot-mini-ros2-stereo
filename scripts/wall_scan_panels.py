#!/usr/bin/env python3
"""Stand each detected wall (from /partition/wall_scan) up as a panel point cloud for RTAB-Map.

The wall scan is a floor-level line: every valid beam is the foot of a partition
panel. White panels have no stereo depth, so RTAB-Map's 3D map shows them only
as a line of points. This node turns every valid beam into a vertical column of
points from the panel base to the panel top (0.005-0.2045 m above the floor)
and publishes it, with the scan's stamp and frame, as PointCloud2 on
/partition/wall_panels. Feed that to RTAB-Map as its scan cloud
(subscribe_scan_cloud, scan_cloud_topic) so the detected walls are stacked as
panels in the 3D map and the 2D grid.

The scan frame (stereo_camera_link) is the left lens, --camera-height above
the floor, so the panel spans z = base - height .. top - height in that frame.
"""

import argparse

import numpy as np

PANEL_BASE_M = .005
PANEL_TOP_M = .2045


def panel_points(ranges, angle_min, angle_increment, range_min, range_max,
                 camera_height=.099, base=PANEL_BASE_M, top=PANEL_TOP_M, step=.02, beam_stride=1):
    """(N, 3) float32 points in the scan frame for every valid beam, stacked base..top."""
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    valid[np.arange(len(ranges)) % beam_stride != 0] = False
    r, a = ranges[valid], angles[valid]
    levels = np.append(np.arange(base, top, step), top) - camera_height
    out = np.empty((len(r) * len(levels), 3), np.float32)
    out[:, 0] = np.repeat(r * np.cos(a), len(levels))
    out[:, 1] = np.repeat(r * np.sin(a), len(levels))
    out[:, 2] = np.tile(levels, len(r))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--scan', default='/partition/wall_scan')
    parser.add_argument('--output', default='/partition/wall_panels')
    parser.add_argument('--camera-height', type=float, default=.099, help='scan frame height above floor (m)')
    parser.add_argument('--height-step', type=float, default=.02)
    parser.add_argument('--beam-stride', type=int, default=1, help='use every Nth beam')
    args = parser.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2

    rclpy.init()
    node = rclpy.create_node('jetbot_wall_scan_panels')
    publisher = node.create_publisher(PointCloud2, args.output, qos_profile_sensor_data)

    def on_scan(scan):
        points = panel_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                              scan.range_max, args.camera_height, step=args.height_step,
                              beam_stride=args.beam_stride)
        publisher.publish(point_cloud2.create_cloud_xyz32(scan.header, points.tolist()))

    node.create_subscription(LaserScan, args.scan, on_scan, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
