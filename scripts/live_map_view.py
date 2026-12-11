#!/usr/bin/env python3
"""Live room map with the nano's pose (read only: subscribes, never commands).

    ROS_DOMAIN_ID=16 ROS_STATIC_PEERS=192.168.0.23 python3 scripts/live_map_view.py \
        --goal-marker 23 [--pose-hint 0.2,1.85,180 --hint-anchor -0.228,0.821,-176.7]

Draws the surveyed walls (docker/nano_autonomy/room_walls.json), markers 22-25, the pose from
/nano/pose_json as an arrow with a 2-std circle (green: marker fix, orange: carried by
IMU/motor since the fix, purple: hand-placed hint), the trail, the planned route to the goal
marker's viewpoint (GoalPlanner, recomputed here), and the last marker id with its age.
/nano/autonomy_status adds the last command. About 5 Hz.

--pose-hint / --hint-anchor: after the robot was carried, the localizer keeps its old fix;
the hint moves with the localizer's motion since the anchor (the localizer pose when the
hint was given), as nano_autonomy's hint mode does, until a new marker fix.
"""

import argparse
import json
import math
from pathlib import Path
import sys
from time import monotonic

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'src/jetbot_stereo')]
import nano_autonomy as na  # noqa: E402

COLORS = {'marker': '#1a9850', 'imu': '#f39c12', 'motor': '#f39c12', 'hint': '#8e44ad',
          'hint_spent': '#8e44ad', 'none': '#7f8c8d'}


def triple(text):
    return tuple(float(v) for v in text.split(','))


def displayed_pose(report, hint, viewer_started, now):
    """The pose to draw: the localizer's, or the hint while no marker fix is newer than the viewer."""
    if not report or 'x_m' not in report:
        return None
    since = report.get('since_marker_s')
    fresh_fix = since is not None and now - since >= viewer_started
    if hint is not None and not fresh_fix:
        return hint(report)
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--room', type=Path, default=HERE.parent / 'docker/nano_autonomy/room_walls.json')
    ap.add_argument('--goal-marker', type=int, default=23)
    ap.add_argument('--pose-hint', type=triple)
    ap.add_argument('--hint-anchor', type=triple, help='localizer x,y,yaw when the hint was given')
    ap.add_argument('--rate', type=float, default=5.)
    a = ap.parse_args()

    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    import rclpy
    from std_msgs.msg import String

    data = json.loads(a.room.read_text())
    walls = na.load_room(a.room)
    markers = data['markers']
    planner = na.GoalPlanner(walls, markers[str(a.goal_marker)]) if str(a.goal_marker) in markers else None
    hint = None
    if a.pose_hint:
        hint = na.HintPose(a.pose_hint, budget_m=math.inf)
        if a.hint_anchor:
            hint.anchor = (a.hint_anchor[0], a.hint_anchor[1], math.radians(a.hint_anchor[2]))
            hint.last = a.hint_anchor[:2]

    rclpy.init()
    node = rclpy.create_node('live_map_view')
    s = dict(pose=None, pose_time=None, status=None)
    node.create_subscription(String, '/nano/pose_json',
                             lambda m: s.update(pose=json.loads(m.data), pose_time=monotonic()), 10)
    node.create_subscription(String, '/nano/autonomy_status', lambda m: s.update(status=json.loads(m.data)), 10)
    started = monotonic()

    plt.ion()
    fig, ax = plt.subplots(figsize=(10, 6.5))
    fig.canvas.manager.set_window_title('nano live map')
    for (x0, y0), (x1, y1) in walls:
        ax.plot([x0, x1], [y0, y1], color='#222831', lw=4, solid_capstyle='butt')
    for mid, mk in markers.items():
        yaw = math.radians(mk['normal_yaw_deg'])
        ax.plot(mk['x_m'], mk['y_m'], 's', color='#2c7fb8', ms=7)
        ax.arrow(mk['x_m'], mk['y_m'], .15 * math.cos(yaw), .15 * math.sin(yaw), color='#2c7fb8', width=.01)
        ax.annotate('ArUco %s' % mid, (mk['x_m'], mk['y_m']), xytext=(6, -14), textcoords='offset points',
                    color='#2c7fb8', fontsize=9)
    if planner is not None:
        ax.plot(*planner.goal, '*', color='#d7301f', ms=14)
        ax.annotate('goal m%d' % a.goal_marker, planner.goal, xytext=(6, 6), textcoords='offset points',
                    color='#d7301f')
    ax.set_xlim(-3.2, 1.6); ax.set_ylim(-.7, 2.5); ax.set_aspect('equal')
    ax.set_xlabel('map X (m)'); ax.set_ylabel('map Y (m)'); ax.grid(alpha=.25)
    route, = ax.plot([], [], '--', color='#d7301f', lw=1.5)
    trail, = ax.plot([], [], '-', color='#555', lw=1, alpha=.7)
    body, = ax.plot([], [], 'o', ms=10)
    heading, = ax.plot([], [], '-', lw=3)
    circle = Circle((0, 0), 0., fill=False, ls=':', lw=1.5)
    ax.add_patch(circle)
    text = ax.text(.01, .99, 'waiting for /nano/pose_json ...', transform=ax.transAxes, va='top',
                   family='monospace', fontsize=9, bbox=dict(fc='white', alpha=.85, ec='#ccc'))
    xs, ys = [], []
    last_plan = -math.inf
    try:
        while plt.fignum_exists(fig.number):
            end = monotonic() + 1. / a.rate
            while monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)
            now = monotonic()
            p = displayed_pose(s['pose'], hint, started, now) if s['pose'] else None
            if p:
                x, y, yaw = p['x_m'], p['y_m'], math.radians(p['yaw_deg'])
                color = COLORS.get(p.get('source'), '#7f8c8d')
                if not xs or math.hypot(x - xs[-1], y - ys[-1]) > .01:
                    xs.append(x); ys.append(y)
                trail.set_data(xs, ys)
                body.set_data([x], [y]); body.set_color(color)
                heading.set_data([x, x + .2 * math.cos(yaw)], [y, y + .2 * math.sin(yaw)]); heading.set_color(color)
                circle.center, circle.radius = (x, y), 2 * min(p.get('std_m', .5), 1.)
                circle.set_edgecolor(color)
                if planner is not None and now - last_plan > 1.:
                    last_plan = now
                    path, _ = planner.plan((x, y))
                    route.set_data([q[0] for q in path], [q[1] for q in path])
                st = s['status'] or {}
                age = now - s['pose_time']
                text.set_text('\n'.join([
                    'pose  (%.2f, %.2f)  %.0f deg   std %.2f m   source %s' % (x, y, p['yaw_deg'], p.get('std_m', -1),
                                                                         p.get('source')),
                    'last marker %s, %.0f s ago   report %.1f s old' % (
                        s['pose'].get('marker_id'), s['pose'].get('since_marker_s') or -1, age),
                    'autonomy: %s %s  (%s)' % (st.get('command', '-'), st.get('reason', ''),
                                               'driving' if st.get('execute') else 'not running / dry'),
                    'green marker fix  orange IMU-carried  purple hint   circle = 2 std   red dashes = route']))
            fig.canvas.draw_idle()
            plt.pause(.001)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
