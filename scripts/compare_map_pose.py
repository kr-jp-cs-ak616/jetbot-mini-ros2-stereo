#!/usr/bin/env python3
"""Compare the map pose estimate with a tape-measured floor point.

`sample`: with the robot stopped on a measured point, average the map pose of
stereo_camera_link (left lens) for a few seconds and append one CSV row.
`show`: publish the CSV rows as RViz markers (green = measured, red = estimate).
"""

import argparse
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import time

FIELDS = (
    'time_utc', 'label', 'source', 'true_x_m', 'true_y_m', 'true_yaw_deg',
    'est_x_m', 'est_y_m', 'est_yaw_deg', 'error_xy_cm', 'error_x_cm', 'error_y_cm',
    'error_yaw_deg', 'spread_xy_cm', 'spread_yaw_deg', 'samples', 'note',
)
MAX_STATIONARY_SPREAD_M = .02


def wrap_deg(angle):
    return (angle + 180.) % 360. - 180.


def yaw_from_quaternion(q):
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


def summarize(poses):
    """Mean and spread of (x, y, yaw_rad) samples; yaw uses a circular mean."""
    if not poses:
        raise ValueError('no pose samples')
    n = len(poses)
    mx = sum(p[0] for p in poses) / n
    my = sum(p[1] for p in poses) / n
    myaw = math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses))
    spread_xy = math.sqrt(sum((p[0] - mx) ** 2 + (p[1] - my) ** 2 for p in poses) / n)
    spread_yaw = math.sqrt(sum(wrap_deg(math.degrees(p[2] - myaw)) ** 2 for p in poses) / n)
    return dict(x=mx, y=my, yaw_deg=math.degrees(myaw), spread_xy_m=spread_xy,
                spread_yaw_deg=spread_yaw, samples=n)


def comparison_row(label, source, truth, estimate, note='', now=None):
    """truth: (x_m, y_m, yaw_deg or None); estimate: summarize() output."""
    tx, ty, tyaw = truth
    dx, dy = estimate['x'] - tx, estimate['y'] - ty
    yaw_error = '' if tyaw is None else f"{wrap_deg(estimate['yaw_deg'] - tyaw):.1f}"
    now = now or datetime.now(timezone.utc)
    return dict(
        time_utc=now.strftime('%Y-%m-%dT%H:%M:%SZ'), label=label, source=source,
        true_x_m=f'{tx:.3f}', true_y_m=f'{ty:.3f}',
        true_yaw_deg='' if tyaw is None else f'{wrap_deg(tyaw):.1f}',
        est_x_m=f"{estimate['x']:.3f}", est_y_m=f"{estimate['y']:.3f}",
        est_yaw_deg=f"{estimate['yaw_deg']:.1f}",
        error_xy_cm=f'{math.hypot(dx, dy) * 100:.1f}', error_x_cm=f'{dx * 100:.1f}',
        error_y_cm=f'{dy * 100:.1f}', error_yaw_deg=yaw_error,
        spread_xy_cm=f"{estimate['spread_xy_m'] * 100:.1f}",
        spread_yaw_deg=f"{estimate['spread_yaw_deg']:.1f}",
        samples=str(estimate['samples']), note=note,
    )


def append_row(path, row):
    path.parent.mkdir(parents=True, exist_ok=True)
    new = not path.exists() or path.stat().st_size == 0
    with path.open('a', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        if new:
            writer.writeheader()
        writer.writerow(row)


def read_rows(path):
    with path.open(newline='') as handle:
        return list(csv.DictReader(handle))


def error_summary(rows):
    errors = sorted(float(r['error_xy_cm']) for r in rows if r.get('error_xy_cm'))
    if not errors:
        return None
    mid = len(errors) // 2
    median = errors[mid] if len(errors) % 2 else (errors[mid - 1] + errors[mid]) / 2
    rms = math.sqrt(sum(e * e for e in errors) / len(errors))
    return dict(count=len(errors), median_cm=median, rms_cm=rms, max_cm=errors[-1])


def collect(args):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('compare_map_pose')
    buffer = Buffer()
    TransformListener(buffer, node)
    extra = []
    if args.extra_topic:
        node.create_subscription(
            PoseWithCovarianceStamped, args.extra_topic,
            lambda m: extra.append((m.pose.pose.position.x, m.pose.pose.position.y,
                                    yaw_from_quaternion(m.pose.pose.orientation))), 10)
    poses, last_stamp = [], None
    deadline = time.monotonic() + args.seconds + 5.
    started = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                tf = buffer.lookup_transform(args.map_frame, args.base_frame, Time(),
                                             timeout=Duration(seconds=.05))
            except Exception:
                continue
            # Only count new transforms, so a stale pose cannot fill the average.
            # Wall-clock age is not checked because the Nano and laptop clocks may differ.
            stamp = Time.from_msg(tf.header.stamp)
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            started = started or time.monotonic()
            t, q = tf.transform.translation, tf.transform.rotation
            poses.append((t.x, t.y, yaw_from_quaternion(q)))
            if time.monotonic() - started >= args.seconds:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return poses, extra


def cmd_sample(args):
    truth = (args.x, args.y, args.yaw_deg)
    poses, extra = collect(args)
    if len(poses) < 3:
        raise SystemExit(f'{args.map_frame} → {args.base_frame} 위치를 3번 이상 받지 못했습니다 '
                         f'({len(poses)}번). start_reference_localization.sh가 실행 중이고 '
                         'RViz에 추정 위치가 보이는지 확인하세요.')
    rows = [('tf', summarize(poses))]
    if extra:
        rows.append((args.extra_topic, summarize(extra)))
    elif args.extra_topic:
        print(f'{args.extra_topic}에서 메시지를 받지 못해 해당 비교는 건너뜁니다.')
    for source, estimate in rows:
        note = args.note
        if estimate['spread_xy_m'] > MAX_STATIONARY_SPREAD_M:
            note = (note + '; ' if note else '') + 'unstable_estimate'
            print(f"경고: 측정 중 추정 위치가 {estimate['spread_xy_m'] * 100:.1f} cm 흔들렸습니다. "
                  '로봇이 멈춰 있었는지 확인하세요.')
        row = comparison_row(args.label, source, truth, estimate, note)
        append_row(args.csv, row)
        yaw = f", 방향 차이 {row['error_yaw_deg']}°" if row['error_yaw_deg'] else ''
        print(f"[{args.label} / {source}] 실측 ({row['true_x_m']}, {row['true_y_m']}) "
              f"추정 ({row['est_x_m']}, {row['est_y_m']}) → 거리 차이 {row['error_xy_cm']} cm"
              f" (X {row['error_x_cm']}, Y {row['error_y_cm']}){yaw}, 표본 {row['samples']}개")
    summary = error_summary([r for r in read_rows(args.csv) if r['source'] == 'tf'])
    if summary:
        print(f"누적 {summary['count']}점: 중앙값 {summary['median_cm']:.1f} cm, "
              f"RMS {summary['rms_cm']:.1f} cm, 최대 {summary['max_cm']:.1f} cm → {args.csv}")


def build_markers(rows, frame, stamp):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    def marker(ns, ident, kind, rgba, scale):
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, stamp
        m.ns, m.id, m.type, m.action = ns, ident, kind, Marker.ADD
        m.pose.orientation.w = 1.
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    out = MarkerArray()
    clear = Marker()
    clear.header.frame_id, clear.action = frame, Marker.DELETEALL
    out.markers.append(clear)
    for i, r in enumerate(rows):
        tx, ty = float(r['true_x_m']), float(r['true_y_m'])
        ex, ey = float(r['est_x_m']), float(r['est_y_m'])
        truth = marker('measured', i, Marker.CYLINDER, (.1, .8, .2, .9), (.04, .04, .01))
        truth.pose.position.x, truth.pose.position.y = tx, ty
        est = marker('estimate', i, Marker.SPHERE, (.9, .15, .1, .9), (.035, .035, .035))
        est.pose.position.x, est.pose.position.y, est.pose.position.z = ex, ey, .02
        line = marker('error', i, Marker.LINE_STRIP, (1., .9, .1, 1.), (.006, 0., 0.))
        line.points = [Point(x=tx, y=ty, z=.01), Point(x=ex, y=ey, z=.02)]
        text = marker('label', i, Marker.TEXT_VIEW_FACING, (1., 1., 1., 1.), (0., 0., .04))
        text.pose.position.x, text.pose.position.y, text.pose.position.z = tx, ty, .08
        text.text = f"{r['label']} {r['error_xy_cm']}cm"
        out.markers += [truth, est, line, text]
    return out


def cmd_show(args):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import MarkerArray

    rclpy.init()
    node = rclpy.create_node('compare_map_pose_markers')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(MarkerArray, '/pose_comparison/markers', qos)
    state = {'mtime': None}

    def refresh():
        if not args.csv.exists():
            return
        mtime = args.csv.stat().st_mtime
        if mtime == state['mtime']:
            return
        state['mtime'] = mtime
        rows = [r for r in read_rows(args.csv) if r['source'] == args.source]
        publisher.publish(build_markers(rows, args.map_frame, node.get_clock().now().to_msg()))
        summary = error_summary(rows)
        if summary:
            node.get_logger().info(
                f"{summary['count']}점 표시: 중앙값 {summary['median_cm']:.1f} cm, "
                f"최대 {summary['max_cm']:.1f} cm")

    node.create_timer(1., refresh)
    refresh()
    print('RViz의 /pose_comparison/markers에 표시 중입니다. Ctrl+C로 종료합니다.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    project = Path(__file__).resolve().parents[1]
    default_csv = project / 'captures' / 'pose-comparison' / 'comparison.csv'
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--csv', type=Path, default=default_csv)
    parser.add_argument('--map-frame', default='map')
    sub = parser.add_subparsers(dest='command', required=True)
    sample = sub.add_parser('sample', help='record one measured point')
    sample.add_argument('--label', required=True, help='point name, e.g. P1')
    sample.add_argument('--x', required=True, type=float, help='measured map X of the left lens (m)')
    sample.add_argument('--y', required=True, type=float, help='measured map Y of the left lens (m)')
    sample.add_argument('--yaw-deg', type=float, help='measured heading, degrees CCW from map +X')
    sample.add_argument('--seconds', type=float, default=3.)
    sample.add_argument('--base-frame', default='stereo_camera_link')
    sample.add_argument('--extra-topic', default='',
                        help='optional PoseWithCovarianceStamped topic to compare too, '
                             'e.g. /rtabmap/localization_pose')
    sample.add_argument('--note', default='')
    show = sub.add_parser('show', help='publish recorded points to RViz')
    show.add_argument('--source', default='tf')
    args = parser.parse_args()
    if args.command == 'sample':
        values = [args.x, args.y] + ([] if args.yaw_deg is None else [args.yaw_deg])
        if not all(map(math.isfinite, values)) or not .5 <= args.seconds <= 30:
            parser.error('좌표는 유한한 숫자, seconds는 0.5~30이어야 합니다.')
        if not args.label.strip():
            parser.error('label은 비어 있지 않아야 합니다.')
        cmd_sample(args)
    else:
        cmd_show(args)


if __name__ == '__main__':
    main()
