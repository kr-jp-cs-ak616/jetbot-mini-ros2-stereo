import importlib.util
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('nano_autonomy', ROOT / 'scripts/nano_autonomy.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

OK = dict(battery_voltage=11.8, enabled=True)


def ready(policy, now=0.):
    policy.begin(now)
    policy.on_status(OK, now)
    policy.on_image(now)


def view(policy, state, at, hint=None):
    policy.on_check(dict(state=state, turn_hint=hint), at)


def test_waits_for_a_view_taken_after_stopping():
    p = m.Policy(settle_s=.3)
    ready(p)
    view(p, 'clear', .1)                    # before stop + settle
    p.on_status(OK, .2); p.on_image(.2)
    assert p.step(.2) == ('stop', 'waiting_for_view')
    view(p, 'clear', .35)
    p.on_status(OK, .4); p.on_image(.4)
    assert p.step(.4) == ('forward', 'clear')


def test_forward_pulse_then_stop_and_look_again():
    p = m.Policy(forward_pulse_s=.25, settle_s=.3)
    ready(p)
    view(p, 'clear', .4)
    p.on_status(OK, .5); p.on_image(.5)
    assert p.step(.5)[0] == 'forward'
    p.on_status(OK, .6)
    assert p.step(.6) == ('forward', 'pulse')
    p.on_status(OK, .8)
    assert p.step(.8) == ('stop', 'pulse_done')
    view(p, 'clear', .9)                    # too soon after stopping
    p.on_status(OK, .95); p.on_image(.95)
    assert p.step(.95) == ('stop', 'waiting_for_view')


def test_stale_view_is_not_used():
    p = m.Policy(settle_s=.3, max_check_age_s=.5)
    ready(p)
    view(p, 'clear', .4)
    p.on_status(OK, 1.); p.on_image(1.)
    assert p.step(1.) == ('stop', 'waiting_for_view')


def test_blocked_and_unknown_turn_toward_hint_and_keep_direction():
    p = m.Policy(settle_s=0., turn_settle_s=0., turn_pulse_s=.12)
    ready(p)
    view(p, 'blocked', .1, hint='right')
    p.on_status(OK, .1)
    assert p.step(.1) == ('right', 'blocked')
    p.on_status(OK, .3)
    assert p.step(.3) == ('stop', 'pulse_done')
    view(p, 'unknown', .35, hint='left')    # keep turning the same way while blocked
    p.on_status(OK, .4); p.on_image(.4)
    assert p.step(.4) == ('right', 'unknown')


def test_forward_aborts_when_view_during_pulse_is_blocked():
    p = m.Policy(forward_pulse_s=.25, settle_s=0.)
    ready(p)
    view(p, 'clear', .1)
    assert p.step(.1)[0] == 'forward'
    view(p, 'blocked', .2)
    p.on_status(OK, .2)
    assert p.step(.2) == ('stop', 'blocked_while_moving')


def test_ends_on_limits():
    for setup, reason in ((lambda p: None, 'time_limit'),):
        p = m.Policy(duration_s=1.)
        ready(p)
        p.on_status(OK, 1.); p.on_image(1.)
        assert p.step(1.) == ('stop', reason)
        assert p.step(1.1) == ('stop', reason)
    p = m.Policy(); ready(p)
    p.on_status(dict(battery_voltage=10.6), .1)
    assert p.step(.1) == ('stop', 'battery 10.60 V')
    p = m.Policy(status_timeout_s=1.); ready(p)
    assert p.step(1.5) == ('stop', 'status_stale')
    p = m.Policy(image_timeout_s=1.); ready(p)
    p.on_status(OK, 1.5)
    assert p.step(1.5) == ('stop', 'camera_wait')
    p.on_status(OK, 1.6 + m.CAMERA_WAIT_S)
    assert p.step(1.6 + m.CAMERA_WAIT_S) == ('stop', 'camera_stale')
    p = m.Policy(); ready(p)
    p.on_status(dict(OK, fault='overcurrent'), .1)
    assert p.step(.1) == ('stop', 'fault overcurrent')


def test_gives_up_after_a_full_turn_without_a_clear_way():
    p = m.Policy(settle_s=0., turn_settle_s=0., max_turns_without_clear=3, turn_pulse_s=.1)
    ready(p)
    t = 0.
    for _ in range(3):
        t += .2; view(p, 'blocked', t); p.on_status(OK, t); p.on_image(t)
        assert p.step(t)[0] in ('left', 'right')
        t += .2; p.on_status(OK, t)
        assert p.step(t) == ('stop', 'pulse_done')
    t += .1; view(p, 'blocked', t); p.on_status(OK, t)
    assert p.step(t) == ('stop', 'no_clear_way')


def test_assess_hints_away_from_the_side_with_obstacles():
    rng = np.random.default_rng(1)
    # flat floor 9.4 cm below the lens, plus a box 0.3 m to the right at 0.7 m
    floor = np.column_stack((rng.uniform(-.5, .5, 6000), np.full(6000, .094), rng.uniform(.4, 1.5, 6000)))
    box = np.column_stack((rng.uniform(.2, .4, 400), rng.uniform(-.05, .05, 400), rng.uniform(.65, .75, 400)))
    result = m.assess(np.vstack((floor, box)), .094, 0., .5, 0.)
    assert result['state'] == 'clear'
    assert result['side_points'][1] > result['side_points'][0]
    assert result['turn_hint'] == 'left'


def test_twist_values():
    assert m.twist_values('forward') == (.04, 0.)
    assert m.twist_values('left')[1] > 0 > m.twist_values('right')[1]
    assert m.twist_values('stop') == (0., 0.)


def test_floating_and_too_near_points_do_not_block():
    rng = np.random.default_rng(2)
    floor = np.column_stack((rng.uniform(-.5, .5, 6000), np.full(6000, .094), rng.uniform(.4, 1.5, 6000)))
    # mismatched background: 16 cm above the floor at 0.39 m, nothing below it
    floating = np.column_stack((rng.uniform(-.05, .05, 300), np.full(300, -.066), rng.uniform(.385, .395, 300)))
    # false floor matches at the SGBM search limit
    near = np.column_stack((rng.uniform(-.05, .05, 300), rng.uniform(.0, .05, 300), rng.uniform(.33, .36, 300)))
    result = m.assess(np.vstack((floor, floating, near)), .094, 0., .5, 0.)
    assert result['state'] == 'clear'
    wall = np.column_stack((rng.uniform(-.3, .3, 3000), rng.uniform(-.1, .09, 3000), np.full(3000, .45)))
    assert m.assess(np.vstack((floor[floor[:, 2] < .45], wall)), .094, 0., .5, 0.)['state'] == 'blocked'


def line(x0, x1, z, n=60):
    return np.column_stack((np.linspace(x0, x1, n), np.full(n, z)))


def test_wall_line_across_corridor_beyond_check_is_clear():
    r = m.wall_corridor(line(-.5, .5, 1.2), 0., .5)
    assert r['state'] == 'clear' and abs(r['clearance_m'] - 1.2) < 1e-9


def test_wall_line_within_check_is_blocked():
    assert m.wall_corridor(line(-.5, .5, .45), 0., .5)['state'] == 'blocked'


def test_gap_in_line_inside_corridor_is_unknown():
    # something in front hides part of the floor line: never 'clear'
    points = np.vstack((line(-.5, -.03, 1.2, 40), line(.05, .5, 1.2, 40)))
    assert m.wall_corridor(points, 0., .5)['state'] == 'unknown'
    assert m.wall_corridor(np.zeros((0, 2)), 0., .5)['state'] == 'unknown'


def test_combine_prefers_wall_evidence_and_falls_back_to_stereo():
    stereo = dict(state='blocked', clearance_m=.41, turn_hint='left')
    r = m.combine(stereo, dict(state='clear', clearance_m=1.2, coverage=1.))  # floor line beats false stereo
    assert r['state'] == 'clear' and r['source'] == 'wall' and r['turn_hint'] == 'left'
    r = m.combine(dict(state='unknown', clearance_m=None), dict(state='unknown', clearance_m=None, coverage=.5))
    assert r['state'] == 'unknown' and r['source'] == 'stereo'


def test_view_older_than_compute_time_is_still_used_when_limit_allows():
    p = m.Policy(settle_s=.3, max_check_age_s=.5)
    ready(p)
    view(p, 'clear', .4)
    p.on_status(OK, 1.1); p.on_image(1.1)
    assert p.step(1.1) == ('stop', 'waiting_for_view')
    p.max_check_age = .5 + 1.5 * .6
    assert p.step(1.1) == ('forward', 'clear')


ROOM = [[[-.425, -.403], [-.425, .453]], [[-.4235, -.4015], [1.3545, -.4015]],
        [[-.4235, .4515], [.4765, .4515]], [[1.356, -.403], [1.356, 2.31]], [[-.4385, 1.4035], [1.3545, 1.4035]]]


def pose(x, y, yaw, std=.03):
    return dict(x_m=x, y_m=y, yaw_deg=yaw, std_m=std, source='marker')


def test_map_clearance_toward_marker_24_wall():
    r = m.map_corridor(pose(.93, .81, -90), ROOM, .5)
    assert r['state'] == 'clear' and abs(r['clearance_m'] - 1.2115) < .01
    assert m.map_corridor(pose(.93, -.05, -90), ROOM, .5)['state'] == 'blocked'


def test_map_needs_a_trusted_pose_inside_the_survey():
    assert m.map_corridor(pose(.93, .81, -90, std=.2), ROOM, .5)['reason'] == 'pose_not_trusted'
    assert m.map_corridor(pose(.93, .81, -90), ROOM, .5, now_age_s=2.)['reason'] == 'pose_not_trusted'
    assert m.map_corridor(pose(-1.2, 0., 0.), ROOM, .5)['reason'] == 'outside_survey'
    assert m.map_corridor(None, ROOM, .5)['state'] == 'unknown'


def test_map_turn_hint_points_to_more_room():
    # facing the top wall with the right wall close on the right: turn left
    # (lens pose; the robot circle (r 0.125) is centred 5 cm right of it: x <= 1.18 fits)
    r = m.map_corridor(pose(1.15, .9, 90), ROOM, .5)
    assert r['state'] == 'blocked' and r['turn_hint'] == 'left'


def test_map_fills_camera_unknown_but_camera_wins():
    unknown = dict(state='unknown', clearance_m=None)
    room_clear = dict(state='clear', clearance_m=1.2, turn_hint='right')
    r = m.combine(dict(unknown), dict(unknown, coverage=0.), room_clear)
    assert r['state'] == 'clear' and r['source'] == 'map'
    r = m.combine(dict(state='blocked', clearance_m=.3, turn_hint=None), dict(unknown, coverage=0.), room_clear)
    assert r['state'] == 'blocked' and r['source'] == 'stereo' and r['turn_hint'] == 'right'
    r = m.combine(dict(unknown), dict(state='blocked', clearance_m=.4, coverage=.5), room_clear)
    assert r['state'] == 'blocked' and r['source'] == 'wall'
    r = m.combine(dict(unknown), dict(unknown, coverage=0.), dict(state='blocked', clearance_m=.45))
    assert r['state'] == 'blocked' and r['source'] == 'map'


def test_forward_pulse_grows_with_clearance_but_keeps_the_margin():
    assert m.forward_pulse_s(.52) == .25
    assert m.forward_pulse_s(None) == .25
    assert abs(m.forward_pulse_s(.6) - 2 / 3) < 1e-9          # (0.6-0.5)/0.15
    assert m.forward_pulse_s(1.2) == 1.
    for c in (.51, .55, .6, .7, .9, 1.5):
        assert c - .15 * m.forward_pulse_s(c) >= m.STOP_MARGIN_M - 1e-9


def test_policy_uses_clearance_for_the_pulse_length():
    p = m.Policy(settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=1.2), .1)
    assert p.step(.1) == ('forward', 'clear')
    p.on_status(OK, 1.9)
    assert p.step(1.9) == ('forward', 'pulse')            # up to MAX_FORWARD_PULSE_S (2 s)
    p.on_status(OK, 2.11)
    assert p.step(2.11) == ('stop', 'pulse_done')


def test_in_place_turns_do_not_grow_the_map_position_std():
    pose = dict(x_m=.9, y_m=.2, yaw_deg=-85., source='motor', since_marker_s=4., std_m=.15)
    pulses = [(97., 'left', .12), (98., 'right', .12), (99., 'forward', .5)]
    p = m.map_pose(pose, pulses, 100.)
    assert abs(p['std_m'] - (m.POSE_BASE_STD_M + m.POSE_STD_PER_FORWARD_S * .5)) < 1e-9
    # a pulse before the fix does not count
    assert m.driven_since_fix([(90., 'forward', 1.)], 100., 4.) == (0., 0.)


def test_long_turning_since_the_fix_makes_the_map_pose_untrusted():
    pose = dict(x_m=.9, y_m=.2, yaw_deg=-85., source='motor', since_marker_s=10., std_m=.2)
    pulses = [(91. + .2 * i, 'left', .12) for i in range(30)]       # 3.6 s of turning
    p = m.map_pose(pose, pulses, 100.)
    assert m.map_corridor(p, ROOM, .5)['reason'] == 'pose_not_trusted'


def test_turns_are_one_long_pulse_with_a_shorter_settle():
    p = m.Policy(settle_s=.3)
    assert p.turn_pulse >= .3 and p.turn_settle < p.settle
    ready(p)
    view(p, 'blocked', .4)
    p.on_status(OK, .4); p.on_image(.4)
    assert p.step(.4)[0] == 'left'
    for t in (.5, .6, .7):                      # republished all through the pulse
        p.on_status(OK, t)
        assert p.step(t) == ('left', 'pulse')
    p.on_status(OK, .76)
    assert p.step(.76) == ('stop', 'pulse_done')
    view(p, 'clear', .98)                       # 0.22 s after the turn: settled
    p.on_status(OK, 1.); p.on_image(1.)
    assert p.step(1.)[0] == 'forward'


def test_fix_from_before_the_run_keeps_the_localizer_std():
    pose = dict(x_m=.85, y_m=.53, yaw_deg=55., source='motor', since_marker_s=60., std_m=.27)
    assert m.map_pose(pose, [], 100., started_at=90.)['std_m'] == .27
    assert m.map_corridor(m.map_pose(pose, [], 100., 90.), ROOM, .5)['reason'] == 'pose_not_trusted'


def test_map2_walls_cover_the_area_west_of_the_partition(tmp_path):
    import json as _json
    walls = m.load_room(ROOT / 'docker/nano_autonomy/room_walls.json')
    try:
        pose = dict(x_m=-.785, y_m=-.142, yaw_deg=3.5, std_m=.03)     # behind marker 23
        r = m.map_corridor(pose, walls, .5)
        assert r.get('reason') != 'outside_survey'
        # facing +x the partition at x=-0.425 is 0.36 m ahead: blocked
        assert r['state'] == 'blocked' and abs(r['clearance_m'] - .36) < .06
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


import math  # noqa: E402
import pytest  # noqa: E402


def _room(obstacles=False):
    """Room walls and markers. The planner tests below replay poses from runs before the
    fire extinguisher was put on the map (2026-12-10 16:20); some start where it now is,
    so by default they use the room without the 'obstacles' list."""
    import json as _json
    path = ROOT / 'docker/nano_autonomy/room_walls.json'
    d = _json.loads(path.read_text())
    walls = m.load_room(path)
    if not obstacles:
        walls = d['walls'] + d.get('map2_walls', [])
    return walls, d['markers']


def test_planner_finds_a_route_around_the_partition_to_marker_23():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        assert abs(g.goal[0] - (-1.2265)) < 1e-6 and abs(g.goal[1] - (-.055)) < 1e-6
        path, miss = g.plan((.64, .66))
        assert miss < .05
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        assert 2. < length < 4.
        # never through the partition: every point keeps the robot radius off the walls
        assert all(not g.blocked[g.cell(*p)] for p in path[3:])
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_planner_advice_turns_toward_the_route_then_forward_then_done():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        assert g.advise((.64, .66, math.radians(-90)))[0] == 'turn'          # route goes west
        assert g.advise((.64, .66, math.radians(155)))[0] == 'forward'   # wide of the partition end
        assert g.advise((g.goal[0], g.goal[1], 0.)) [0] == 'done'            # facing +x at marker 23
        assert g.advise((g.goal[0], g.goal[1], math.pi))[0] == 'turn'
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_blocked_spot_makes_the_planner_go_elsewhere_or_stop_nearest():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        path, _ = g.plan((.64, .66))
        # block the gap at the partition's north end
        for x in np.arange(-.7, -.2, .05):
            g.block_ahead((x, .3, math.pi / 2), distance_m=.3, width_m=.3)
        path2, miss = g.plan((.64, .66))
        assert path2 != path
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_policy_follows_goal_advice():
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=1.2, goal=('turn', 'right', .2)), .1)
    assert p.step(.1) == ('right', 'goal_turn')
    p.on_status(OK, .31); assert p.step(.31) == ('stop', 'pulse_done')
    p.on_check(dict(state='clear', clearance_m=1.2, goal=('forward', .06)), .4)
    p.on_status(OK, .4); p.on_image(.4)
    assert p.step(.4) == ('forward', 'goal_forward')
    p.on_status(OK, .9); assert p.step(.9) == ('stop', 'pulse_done')           # 0.06 m / 0.15 m/s
    p.on_check(dict(state='blocked', clearance_m=.4, goal=('forward', 1.)), 1.)
    p.on_status(OK, 1.); p.on_image(1.)
    assert p.step(1.)[1] == 'blocked'                                            # camera wins
    p.on_status(OK, 1.5); p.step(1.5)
    p.on_check(dict(state='clear', goal=('done', 0.)), 1.6)
    p.on_status(OK, 1.6); p.on_image(1.6)
    assert p.step(1.6) == ('stop', 'goal_reached')


def test_reverses_only_along_the_stretch_just_driven():
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    view(p, 'blocked', .1)                              # nothing driven yet: turn, never reverse
    p.on_status(OK, .1); p.on_image(.1)
    assert p.step(.1)[0] in ('left', 'right')
    p.on_status(OK, .5); assert p.step(.5) == ('stop', 'pulse_done')
    p.on_check(dict(state='clear', clearance_m=.6), .6)
    p.on_status(OK, .6); p.on_image(.6)
    assert p.step(.6)[0] == 'forward'
    t = .6 + p.until - .6 + .01
    p.on_status(OK, t); assert p.step(t) == ('stop', 'pulse_done')
    for i in range(2):                                  # at most two reverses in a row
        t += .1
        p.on_check(dict(state='blocked', clearance_m=.3), t)
        p.on_status(OK, t); p.on_image(t)
        assert p.step(t) == ('reverse', 'too_close')
        assert p.until - t <= m.REVERSE_M / p.forward_speed + 1e-9
        t = p.until + .01
        p.on_status(OK, t); assert p.step(t) == ('stop', 'pulse_done')
    t += .1
    p.on_check(dict(state='blocked', clearance_m=.3), t)
    p.on_status(OK, t); p.on_image(t)
    assert p.step(t)[0] in ('left', 'right')


def test_reverse_twist_is_backwards():
    assert m.twist_values('reverse')[0] < 0 and m.twist_values('reverse')[1] == 0


def test_battery_stop_averages_out_motor_dips_but_not_a_low_pack():
    p = m.Policy(settle_s=0.)
    ready(p)
    t = .1
    for v in (11.0, 10.6, 11.0, 10.6):              # dips under load, mean 10.8
        p.on_status(dict(battery_voltage=v), t); p.on_image(t)
        assert p.step(t)[1] != 'battery'
        assert not p.ended
        t += .25
    p.on_status(dict(battery_voltage=10.45), t)
    assert p.step(t) == ('stop', 'battery 10.45 V')  # below 10.5 V: at once
    q = m.Policy(settle_s=0.)
    ready(q)
    for i, v in enumerate((10.68, 10.66, 10.65)):
        q.on_status(dict(battery_voltage=v), .1 + .5 * i); q.on_image(.1 + .5 * i)
        command, reason = q.step(.1 + .5 * i)
    assert reason.startswith('battery')


def test_parse_patrol_goals():
    markers = {'23': {}, '25': {}}
    assert m.parse_goals('m23, m25,0.5:0.2', markers) == [('marker', 23), ('marker', 25), ('point', (.5, .2))]
    with pytest.raises(ValueError):
        m.parse_goals('m99', markers)


def test_planner_point_goal_is_done_when_reached_whatever_the_heading():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, point=(.5, .2))
        assert g.advise((.5, .2, 1.))[0] == 'done'
        g.set_goal(markers['25'])
        assert g.advise((.5, .2, 1.))[0] in ('turn', 'forward')
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_patrol_skips_the_goal_when_there_is_no_clear_way():
    p = m.Policy(settle_s=0., turn_settle_s=0., max_turns_without_clear=2, turn_pulse_s=.1)
    skipped = []
    p.on_stuck = lambda reason: skipped.append(reason) or len(skipped) < 2
    ready(p)
    t = 0.
    for attempt in range(2):
        for _ in range(2):
            t += .2; view(p, 'blocked', t); p.on_status(OK, t); p.on_image(t)
            assert p.step(t)[0] in ('left', 'right')
            t += .2; p.on_status(OK, t)
            assert p.step(t) == ('stop', 'pulse_done')
        t += .1; view(p, 'blocked', t); p.on_status(OK, t); p.on_image(t)
        if attempt == 0:
            assert p.step(t) == ('stop', 'goal_skipped') and not p.ended
            assert p.step(t) == ('stop', 'waiting_for_view')      # needs a new view first
        else:
            assert p.step(t) == ('stop', 'no_clear_way') and p.ended   # last goal: patrol over
    assert skipped == ['no_clear_way', 'no_clear_way']


def test_battery_still_ends_a_patrol():
    p = m.Policy()
    p.on_stuck = lambda reason: True
    ready(p)
    p.on_status(dict(OK, battery_voltage=10.2), .1); p.on_image(.1)
    assert p.step(.1)[1].startswith('battery') and p.ended


def test_path_forward_lets_a_planned_step_through_a_map_only_block():
    """m23 run: the route ran 14-24 cm off a wall but the map check wanted 0.5 m free ahead."""
    room = dict(state='blocked', clearance_m=.40, margin_m=.06, path_clearance_m=.40)
    stereo = dict(state='unknown', clearance_m=None)
    wall = dict(state='unknown', clearance_m=None)
    result = m.combine(stereo, wall, room)
    assert result['state'] == 'blocked' and result['source'] == 'map'
    step = m.path_forward(result, ('forward', 1.5, .5), .04)
    assert step['state'] == 'clear' and step['source'] == 'map_path'
    assert step['path_forward_m'] == pytest.approx(.40 - .06 - m.ROBOT_FRONT_M - m.PATH_MARGIN_M)
    # too little room in front: stays blocked
    tight = m.combine(stereo, wall, dict(room, clearance_m=.25, path_clearance_m=.25))
    assert m.path_forward(tight, ('forward', 1.5, .5), .04)['state'] == 'blocked'
    # a turn, or a camera block, is never changed
    assert m.path_forward(result, ('turn', 'left', .3), .04)['state'] == 'blocked'
    camera = m.combine(dict(state='blocked', clearance_m=.45), wall, room)
    assert m.path_forward(camera, ('forward', 1.5, .5), .04)['state'] == 'blocked'
    walled = m.combine(stereo, dict(state='blocked', clearance_m=.45), room)
    assert m.path_forward(walled, ('forward', 1.5, .5), .04)['state'] == 'blocked'


def test_policy_caps_a_map_path_pulse_to_the_free_room():
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', source='map_path', clearance_m=.4, path_forward_m=.03,
                    goal=('forward', 1.5, .5)), .1)
    assert p.step(.1) == ('forward', 'goal_forward')
    assert p.until == pytest.approx(.1 + .03 / .15)


def test_planner_drops_a_camera_block_where_the_robot_now_stands():
    """m23 run: a person marked as blocked around the robot left it no route."""
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        g.block_ahead((.038, .835, math.radians(-146.7)))
        assert g.advise((-.206, .775, math.radians(-100)))[0] == 'turn'      # not 'done' in place
        path, miss = g.plan((-.206, .775))
        assert miss < .05
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_planner_keeps_wider_off_the_partition_where_the_room_allows():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        path, miss = g.plan((-.206, .775))
        assert miss < .05
        # A*: ~WIDE_M (0.24 m) off the walls along the open part of the route
        assert min(g.wall_dist_m[g.cell(*p)] for p in path[15:-15]) > .22
        # the forward advice carries the distance to the next waypoint
        advice = g.advise((-.206, .775, math.atan2(path[25][1] - .775, path[25][0] + .206)))
        assert advice[0] == 'forward' and 0 < advice[2] <= .6
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_pose_hint_replaces_an_old_fix_until_a_new_one():
    """Carried by hand to (0.2, 1.85): the localizer still said (-0.23, 0.82) with std 0.03."""
    old = dict(x_m=-.228, y_m=.821, yaw_deg=-176.7, std_m=.03, since_marker_s=185., source='imu')
    hint = m.HintPose((.2, 1.85, 180.))
    p = m.map_pose(old, [], 300., started_at=200., hint=hint)
    assert (p['x_m'], p['y_m'], p['yaw_deg'], p['source']) == (.2, 1.85, 180., 'hint')
    assert p['std_m'] == pytest.approx(m.HINT_STD_M)
    assert m.pose_trusted(p)
    # the localizer moves 0.3 m along its own heading (-176.7 deg) and turns 10 deg left:
    # the hint moves 0.3 m along 180 deg and turns the same
    moved = dict(old, x_m=-.228 + .3 * math.cos(math.radians(-176.7)),
                 y_m=.821 + .3 * math.sin(math.radians(-176.7)), yaw_deg=-166.7, since_marker_s=190.)
    q = m.map_pose(moved, [], 305., started_at=200., hint=hint)
    assert (q['x_m'], q['y_m']) == pytest.approx((-.1, 1.85), abs=.002)
    assert q['yaw_deg'] == pytest.approx(-170., abs=.2)
    assert q['std_m'] == pytest.approx(m.HINT_STD_M + m.HINT_STD_PER_M * .3, abs=.002)
    # a marker fix in this run ends hint mode
    fresh = dict(old, since_marker_s=.5, source='marker')
    assert m.map_pose(fresh, [], 300., started_at=200., hint=hint)['x_m'] == -.228


def test_hint_pose_is_spent_after_two_metres_then_search():
    hint = m.HintPose((.2, 1.85, 180.))
    base = dict(x_m=0., y_m=0., yaw_deg=0., std_m=.03, since_marker_s=500.)
    for x in np.arange(0., 2.01, .1):
        p = hint(dict(base, x_m=float(x)))
    assert p['source'] == 'hint' and m.pose_trusted(p)
    assert p['std_m'] == pytest.approx(m.HINT_STD_M + m.HINT_STD_PER_M * 2., abs=.01)   # 0.4 m at 2 m
    p = hint(dict(base, x_m=2.05))
    assert p['source'] == 'hint_spent' and not m.pose_trusted(p)
    assert m.map_corridor(p, ROOM, .5)['reason'] == 'pose_not_trusted'

def test_hint_mode_map_check_keeps_two_std_and_camera_still_stops():
    walls, markers = _room()
    try:
        p = m.HintPose((.2, 1.85, 180.))(dict(x_m=0., y_m=0., yaw_deg=0., std_m=.03))
        room = m.map_corridor(p, walls, .5)
        assert room['state'] == 'clear' and room['margin_m'] == pytest.approx(.4)
        # facing the north wall 0.42 m away: blocked, and too tight for a route step
        north = m.map_corridor(dict(p, yaw_deg=90.), walls, .5)
        unknown = dict(state='unknown', clearance_m=None)
        step = m.path_forward(m.combine(unknown, unknown, north), ('forward', 2., .5), .04)
        assert step['state'] == 'blocked'
        camera = m.combine(dict(state='blocked', clearance_m=.45), unknown, room)
        assert m.path_forward(camera, ('forward', 2., .5), .04)['state'] == 'blocked'
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]

def test_route_to_marker_23_from_north_of_the_upper_partition():
    """2026-12-10: the robot was put at (0.2, 1.85) facing -x, outside the 3d-marker survey."""
    walls, markers = _room()
    try:
        room = m.map_corridor(dict(x_m=.2, y_m=1.85, yaw_deg=180., std_m=.05), walls, .5)
        assert room['state'] == 'clear' and room['clearance_m'] > 1.5         # surveyed now
        north = m.map_corridor(dict(x_m=.2, y_m=1.85, yaw_deg=90., std_m=.05), walls, .5)
        assert north['clearance_m'] == pytest.approx(.425, abs=.03)           # map2 north wall
        g = m.GoalPlanner(walls, markers['23'])
        path, miss = g.plan((.2, 1.85))
        assert miss < .05
        west_end = min(range(len(path)), key=lambda i: path[i][0] if path[i][1] > 1.2 else 9)
        assert path[west_end][0] < -.5                                         # past the partition's tip
        assert all(p[1] > 1.6 for p in path[:10])                              # west first, then south
        assert g.advise((.2, 1.85, math.pi))[0] == 'forward'
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]



def test_marker_to_look_at_on_the_hint_route():
    """Hint mode turns to a marker the camera could read: 25 across the room from the
    partition's west end, 23 from in front of it, nothing through a wall."""
    walls, markers = _room()
    try:
        # 25 is 2.0 m away from the partition's west end: the localizer reads it since
        # 2026-12-11 (limit 2.3 m); further than LOOK_MAX_M it is not turned to
        look = m.marker_to_look_at((-.62, 1.33, math.radians(-51)), markers, walls)
        assert look is not None and look[0] == 25
        try:
            m.LOOK_MAX_M = 1.9
            assert m.marker_to_look_at((-.62, 1.33, math.radians(-51)), markers, walls) is None
        finally:
            m.LOOK_MAX_M = 2.2
        look = m.marker_to_look_at((-.03, .73, 0.), markers, walls)
        assert look[0] == 25
        look = m.marker_to_look_at((-.87, .34, math.radians(-124)), markers, walls)
        assert look[0] == 23 and abs(look[1]) > 60
        # east of the partition, marker 23 (facing -x) is behind its wall
        assert m.marker_to_look_at((.2, 1.85, math.pi), markers, walls) is None
        # too far round the side of marker 23 (~84 deg off its normal)
        assert m.marker_to_look_at((-.6, 1.6, -math.pi / 2), {'23': markers['23']}, walls) is None
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_pose_limit_is_looser_near_the_goal():
    """06:25 run: 0.2-0.3 m from the viewpoint, std 0.11-0.13 m caused full search turns."""
    goal = (-1.2265, -.055)
    near = dict(x_m=-1.078, y_m=.094, yaw_deg=-128., std_m=.112, source='imu')
    assert m.pose_std_limit(near, goal) == m.NEAR_GOAL_MAX_STD_M
    assert m.pose_trusted(near, 0., m.pose_std_limit(near, goal))
    assert m.map_corridor(near, ROOM, .5, 0., m.pose_std_limit(near, goal))['reason'] != 'pose_not_trusted'
    far = dict(near, x_m=-.6, y_m=.9)
    assert m.pose_std_limit(far, goal) == m.MAP_MAX_STD_M
    assert not m.pose_trusted(far, 0., m.pose_std_limit(far, goal))
    assert not m.pose_trusted(dict(near, std_m=.2), 0., m.pose_std_limit(near, goal))
    assert m.pose_std_limit(near, None) == m.MAP_MAX_STD_M


def test_goal_timeout_ends_with_its_own_reason():
    """06:26 run: a goal skipped on timeout was logged as goal_reached."""
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=1., goal=('end', 'goal_skipped_timeout')), .1)
    assert p.step(.1) == ('stop', 'goal_skipped_timeout')


def continuous_policy():
    p = m.Policy(settle_s=0., turn_settle_s=0., continuous=True)
    ready(p)
    return p


def test_continuous_clear_view_in_pulse_extends_forward():
    p = continuous_policy()
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', .045)), .1)
    assert p.step(.1) == ('forward', 'goal_forward')        # 0.3 s pulse
    first_end = p.until
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', .9)), .2)
    assert p.step(.3) == ('forward', 'continued')
    assert p.until > first_end and p.until <= .3 + m.CONTINUOUS_EXTEND_S + 1e-9
    assert p.counts['continued'] == 1
    assert p.step(.31) == ('forward', 'pulse')          # same view: no second extension


def test_continuous_extension_respects_clearance_and_waypoint():
    p = continuous_policy()
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .1)
    p.step(.1)
    end = p.until
    # 0.35 m seen, 0.3 m kept: 5 cm minus what was driven since the view -> too little
    p.on_check(dict(state='clear', clearance_m=.35, goal=('forward', 1.)), .2)
    assert p.step(.3) == ('forward', 'pulse') and p.until == end
    # waypoint 0.06 m away limits it too
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', .06)), .25)
    assert p.step(.3) == ('forward', 'pulse') and p.until == end


def test_continuous_stale_unknown_or_turn_views_do_not_extend():
    p = continuous_policy()
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .1)
    p.step(.1)
    end = p.until
    p.on_check(dict(state='unknown', clearance_m=None, goal=('forward', 1.)), .15)
    assert p.step(.2)[1] == 'pulse'
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('turn', 'left', .3)), .16)
    assert p.step(.2)[1] == 'pulse'
    p.until = 5.
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .17)
    late = .17 + m.CONTINUOUS_MAX_AGE_S + .1
    p.on_status(OK, late); p.on_image(late)
    assert p.step(late)[1] == 'pulse'
    assert p.until == 5.


def test_continuous_blocked_view_stops_at_once_and_pulse_ends_without_views():
    p = continuous_policy()
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .1)
    p.step(.1)
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .2)
    p.step(.25)
    p.on_check(dict(state='blocked', clearance_m=.45), .4)
    assert p.step(.45) == ('stop', 'blocked_while_moving')
    q = continuous_policy()
    q.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .1)
    q.step(.1)
    q.on_status(OK, q.until); q.on_image(q.until)
    assert q.step(q.until + .01) == ('stop', 'pulse_done')


def test_stop_and_look_is_unchanged_without_continuous():
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .1)
    p.step(.1)
    end = p.until
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .2)
    assert p.step(.3) == ('forward', 'pulse') and p.until == end


def test_continuous_age_limit_follows_slow_checks_and_counts_the_driven_distance():
    p = continuous_policy()
    p.continuous_max_age = 1.6
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', .045)), .1)
    p.step(.1)
    p.on_check(dict(state='clear', clearance_m=1.5, goal=('forward', 1.)), .2)
    p.on_status(OK, 1.3); p.on_image(1.3)
    p.until = 1.4
    assert p.step(1.3) == ('forward', 'continued')       # 1.1 s old view still used
    p.on_check(dict(state='clear', clearance_m=.45, goal=('forward', 1.)), .25)
    end = p.until
    assert p.step(1.35)[1] == 'pulse' and p.until == end  # 0.45-0.3-0.165 m: too little


def test_fixed_extinguisher_is_a_closed_obstacle_the_route_to_24_avoids():
    """16:13 m24 run: blocked 90 s at an extinguisher not on the map."""
    data = dict(obstacles=dict(extinguishers=[dict(name='e', x_m=-.18, y_m=.77, radius_m=.1)]))
    ring = m.obstacle_walls(data)
    assert len(ring) == 8 and ring[0][0] == ring[-1][1]
    assert m.ray_hit((-.6, .77), (1., 0.), ring) == pytest.approx(.32, abs=.01)
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls + ring, markers['24'])
        path, miss = g.plan((-1.129, .094))
        assert miss < .05
        assert min(math.hypot(x + .18, y - .77) for x, y in path) > .25
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_map_pose_std_matches_the_refix_errors_seen_on_2026_12_10():
    """Re-fixes after ~0.26 m forward (2 s) were 0.02-0.04 m off; std stays ~2x that, under the map limit."""
    pose = dict(x_m=0., y_m=0., yaw_deg=0., source='imu', since_marker_s=5., std_m=.3)
    p = m.map_pose(pose, [(96., 'forward', 1.), (98., 'forward', 1.)], 100.)
    assert .06 <= p['std_m'] <= m.MAP_MAX_STD_M


def test_open_floor_and_the_narrow_corridor_allow_a_looser_pose_but_wall_corners_do_not():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['22'])
        open_floor = dict(x_m=-.977, y_m=.375)       # 0.53 m from the nearest wall
        corridor = dict(x_m=-.481, y_m=.697)          # 0.22 m from the partition
        assert m.pose_std_limit(open_floor, g.goal, walls) > .18
        assert m.pose_std_limit(corridor, g.goal, walls) == m.NARROW_MAX_STD_M
        assert m.pose_std_limit(dict(x_m=.6, y_m=.4), g.goal, walls) == m.MAP_MAX_STD_M  # 0.13 m from a wall
        assert m.pose_std_limit(open_floor, g.goal) == m.MAP_MAX_STD_M     # no walls given
        assert m.nearest_wall_m((0., 0.), [[[1., -1.], [1., 1.]]]) == pytest.approx(1.)
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_camera_dropout_pauses_then_resumes_with_a_fresh_view():
    """17:05: the CSI capture died mid-run and the run ended camera_stale."""
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=1.5), .1)
    assert p.step(.1)[0] == 'forward'
    p.on_status(OK, 4.)
    assert p.step(4.) == ('stop', 'camera_wait')          # frames stopped at 0 s
    p.on_status(OK, 10.)
    assert p.step(10.) == ('stop', 'camera_wait')
    p.on_check(dict(state='clear', clearance_m=1.5), 9.)   # a view from before the gap ended
    p.on_image(12.); p.on_status(OK, 12.)
    assert p.step(12.) == ('stop', 'waiting_for_view')
    p.on_check(dict(state='clear', clearance_m=1.5), 12.1)
    assert p.step(12.2)[0] == 'forward'
    assert p.counts['camera_wait'] == 1
    q = m.Policy()
    ready(q)
    q.on_status(OK, 40.)
    assert q.step(40.) == ('stop', 'camera_stale')         # gone longer than 3 + 30 s


def test_a_fix_older_than_two_minutes_at_the_start_is_not_used():
    """17:22: a 10-min-old fix was ~0.45 m off; the robot must find a marker first."""
    old = dict(x_m=-.48, y_m=.70, yaw_deg=-6., std_m=.14, since_marker_s=590., source='imu')
    p = m.map_pose(old, [], 1000., started_at=1000.)
    assert p['source'] == 'stale' and not m.pose_trusted(p)
    recent = dict(old, since_marker_s=60.)
    assert m.map_pose(recent, [], 1000., started_at=1000.)['std_m'] == .14
    hinted = m.map_pose(old, [], 1000., started_at=1000., hint=m.HintPose((.2, 1.85, 180.)))
    assert hinted['source'] == 'hint'


def test_map_wall_end_nearer_than_the_seen_floor_line_blocks():
    """17:28 m22e run: wall line clear at 0.67-0.88 m, map 0.28 -> 0.02 m to the partition end."""
    stereo = dict(state='unknown', clearance_m=None, turn_hint=None)
    for wall_m, map_m in ((.88, .284), (.81, .262), (.71, .129), (.67, .016)):
        r = m.combine(stereo, dict(state='clear', clearance_m=wall_m),
                      dict(state='blocked', clearance_m=map_m))
        assert (r['state'], r['source']) == ('blocked', 'map')
    # the camera never clears a map block, whatever it sees
    for wall in (dict(state='clear', clearance_m=.59), dict(state='unknown', clearance_m=None)):
        for st in ('clear', 'unknown'):
            r = m.combine(dict(stereo, state=st), wall, dict(state='blocked', clearance_m=.3))
            assert (r['state'], r['source']) == ('blocked', 'map')
    # a nearer camera block keeps its own distance
    r = m.combine(stereo, dict(state='blocked', clearance_m=.2), dict(state='blocked', clearance_m=.4))
    assert (r['state'], r['source'], r['clearance_m']) == ('blocked', 'wall', .2)


def test_partition_end_approach_from_the_north_is_blocked_by_the_map():
    """m22e: heading south past the partition's east end (0.48, 0.45)."""
    walls = m.load_room(ROOT / 'docker/nano_autonomy/room_walls.json')
    for x, y, yaw in ((.472, .76, -67.4), (.6, .687, -100.7), (.579, .563, -98.), (.561, .445, -100.6)):
        pose = dict(x_m=x, y_m=y, yaw_deg=yaw, std_m=.05, source='imu', since_marker_s=5.)
        room = m.map_corridor(pose, walls, .5)
        r = m.combine(dict(state='unknown', clearance_m=None, turn_hint=None),
                      dict(state='clear', clearance_m=.8), room)
        assert r['state'] == 'blocked', (x, y, room)
        if (x, y) != (.472, .76):      # heading south-east, clear of the end on the route corridor
            assert m.path_forward(r, ('forward', 1., .5), .04)['state'] == 'blocked', (x, y, room)


def test_stereo_row_offset_finds_a_vertical_shift():
    cv2 = pytest.importorskip('cv2')
    rng = np.random.default_rng(1)
    img = (rng.random((240, 320)) * 255).astype(np.uint8)
    img = cv2.GaussianBlur(cv2.resize(img, (640, 480), interpolation=cv2.INTER_NEAREST), (3, 3), 0)
    right = np.roll(img, -20, axis=1)                      # 20 px disparity, rows aligned
    off, n = m.stereo_row_offset(cv2, img, right)
    assert n >= m.STEREO_MIN_MATCHES and abs(off) < 1
    low = np.roll(right, 43, axis=0)                       # 12-10: right image 43 px lower
    off, _ = m.stereo_row_offset(cv2, img, low)
    assert off == pytest.approx(43, abs=1.5)
    blank = np.full_like(img, 128)
    assert m.stereo_row_offset(cv2, img, blank)[0] is None


def _body_gap(lens, walls):
    """Smallest distance from the body outline (from the lens pose) to the walls."""
    ax, ay, yaw = m.axle_pose(lens)
    c, s_ = math.cos(yaw), math.sin(yaw)
    pts = [(ax + f * c - l * s_, ay + f * s_ + l * c)
           for f in (m.BODY_FRONT_M, -m.BODY_REAR_M) for l in (m.BODY_WIDTH_M / 2, -m.BODY_WIDTH_M / 2)]
    edge = [pts[0], pts[1], pts[3], pts[2], pts[0]]
    return min(m.nearest_wall_m((p[0] + (q[0] - p[0]) * t / 10, p[1] + (q[1] - p[1]) * t / 10), walls)
               for p, q in zip(edge, edge[1:]) for t in range(11))


def test_body_geometry_from_the_left_lens():
    ax, ay, _ = m.axle_pose((0., 0., 0.))           # facing +x: right is -y
    assert ax == pytest.approx(-m.LENS_AHEAD_OF_AXLE_M) and ay == pytest.approx(-m.LENS_RIGHT_OF_LEFT_M)
    assert .11 < m.SWEEP_RADIUS_M < .13


def test_route_around_the_partition_end_keeps_the_body_off_it():
    """07:01 m22 run: going east north of the partition, then south past its east end
    (0.4765, 0.4515), the robot turned at the end and its body touched the partition.
    Following the advice (ideal motion) now keeps the whole body >= 5 cm off every wall
    and only turns south once past the end."""
    walls, markers = _room()
    planner = m.GoalPlanner(walls, marker=markers['22'])
    lens, worst, south_x = (.214, .836, math.radians(-1.4)), 9., []
    for _ in range(80):
        advice = planner.advise(m.axle_pose(lens))
        x, y, yaw = lens
        if advice[0] == 'done':
            break
        if advice[0] == 'turn':
            room, escape = m.turn_room(lens, walls, .03)
            if room < 0 and escape:                  # the policy backs up / creeps first
                d = (-1 if escape == 'reverse' else 1) * min(m.TURN_ESCAPE_M, -room + .01)
                lens = (x + d * math.cos(yaw), y + d * math.sin(yaw), yaw)
                worst = min(worst, _body_gap(lens, walls))
                x, y, yaw = lens
            ax, ay, _ = m.axle_pose(lens)
            turn = math.radians(85 * advice[2]) * (1 if advice[1] == 'left' else -1)
            for k in range(1, 6):
                a = yaw + turn * k / 5
                lens = (ax - .05 * math.sin(a) + .03 * math.cos(a), ay + .05 * math.cos(a) + .03 * math.sin(a), a)
                worst = min(worst, _body_gap(lens, walls))
        else:
            step = min(.125, advice[1])
            for k in range(1, 6):
                lens = (x + step * k / 5 * math.cos(yaw), y + step * k / 5 * math.sin(yaw), yaw)
                worst = min(worst, _body_gap(lens, walls))
            if math.sin(yaw) < -.7 and .3 < lens[1] < .6:
                south_x.append(lens[0])
    assert advice[0] == 'done'
    assert worst >= .05
    assert south_x and min(south_x) > .6


def test_turn_too_close_to_a_wall_ahead_backs_up_first():
    walls = [[[0., -1.], [0., 1.]]]                  # wall 8 cm ahead of the lens
    room, escape = m.turn_room((-.08, 0., 0.), walls)
    assert room < 0 and escape == 'reverse'
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='blocked', clearance_m=.08, map=dict(turn_room_m=room, turn_escape=escape)), .1)
    p.on_status(OK, .2); p.on_image(.2)
    assert p.step(.2) == ('reverse', 'turn_room')
    room2, _ = m.turn_room((-.3, 0., 0.), walls)     # well clear: just turn
    assert room2 > 0


def test_m23_run_contact_at_the_partition_end_is_not_driven_or_turned_into():
    """2026-12-11 07:19 m22->m23 run: rounding the north partition's east end (0.4765, 0.4515)
    the map corridor said blocked 0.04 m but path_forward let a 0.1 m step through (its
    +-0.125 m corridor missed the end by ~1 cm, pose std 0.055), and left turns were made with
    the end beside the body (turn room -0.03 m, no escape). Stereo saw nothing: the end was
    beside the robot, outside the +-23 deg view, and the floor gave no matches."""
    walls, _ = _room()
    for x, y, yaw, std in ((.523, .364, 55.2, .055), (.551, .413, 80.1, .03)):
        room = m.map_corridor(pose(x, y, yaw, std), walls, .5)
        result = m.path_forward(dict(state='blocked', source='map', map=room), ('forward', 2., .3), .04)
        assert result['state'] == 'blocked'
    for x, y, yaw, std in ((.56, .421, 54.4, .043), (.569, .52, 80.3, .052)):
        room = m.map_corridor(pose(x, y, yaw, std), walls, .5)
        assert room['turn_room_m'] < 0 and room['turn_escape'] in ('forward', 'reverse')


def test_corridor_hit_sees_a_wall_end_between_the_edge_rays():
    wall = [[[1., .05], [1., 1.]]]                     # ends 5 cm left of the centreline
    assert m.corridor_hit((0., 0.), (1., 0.), .1, wall) == pytest.approx(1.)
    assert math.isinf(m.corridor_hit((0., 0.), (1., 0.), .04, wall))
    beside = [[[-.2, .08], [.3, .08]]]                 # alongside, inside the corridor
    assert m.corridor_hit((0., 0.), (1., 0.), .1, beside) == 0.


def test_goal_step_is_capped_by_the_route_room():
    """2026-12-11 07:33 m22 run: 'clear' 0.45 m steps with 0.07 m route room ended too close."""
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', source='wall', clearance_m=1., goal=('forward', 1., .45),
                    map=dict(state="clear", clearance_m=1., path_clearance_m=.12)), .1)
    assert p.step(.1) == ('forward', 'goal_forward')
    assert p.until == pytest.approx(.1 + (.12 - m.STEP_ROOM_MARGIN_M) / .15)
    q = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(q)
    q.on_check(dict(state='clear', source='wall', clearance_m=1., goal=('forward', 1., .45), turn_hint='left',
                    map=dict(state='clear', clearance_m=1., path_clearance_m=.07)), .1)
    assert q.step(.1) == ('left', 'short_room')


def test_route_keeps_wide_of_the_partition_end():
    """2026-12-11 08:00 m23 run hit the north partition's east end (0.4765, 0.4515) again: the
    route passed 0.185 m from it (6 cm past the robot circle) on an IMU pose with std 0.055-0.09."""
    walls, markers = _room()
    end = (.4765, .4515)
    assert end in m.free_wall_ends(walls)
    g = m.GoalPlanner(walls, markers['23'])
    path, miss = g.plan((.335, .057))
    assert miss < .05
    assert min(math.hypot(p[0] - end[0], p[1] - end[1]) for p in path) >= m.GoalPlanner.END_CLEAR_M - .02
    # from where the robot was (inside that ring) the route moves away before passing it
    for start in ((.571, .26), (.658, .377), (.654, .508)):
        path, miss = g.plan(start)
        here = math.hypot(start[0] - end[0], start[1] - end[1])
        assert miss < .05
        assert min(math.hypot(p[0] - end[0], p[1] - end[1]) for p in path) >= here - .03


G = 9.81


def _feed(mon, t0, seconds, rate_dps=0., accel=(0., 0., G), hz=50):
    kinds = []
    for i in range(int(seconds * hz)):
        k = mon.feed(t0 + i / hz, accel, (0., 0., math.radians(rate_dps)))
        if k:
            kinds.append(k)
    return kinds


def test_contact_monitor_turns_forward_and_bumps():
    mon = m.ContactMonitor(turn_rate_dps=85.)
    _feed(mon, 0., 1.)                                   # settle the vertical
    mon.start('left', 1.)
    assert _feed(mon, 1., .6, rate_dps=80.) == []        # a free turn
    mon.start('right', 2.)
    assert _feed(mon, 2., .6, rate_dps=-5.) == ['turn_stall']   # pinned: hardly turns, once
    mon.start('forward', 3.)
    assert _feed(mon, 3., 1., rate_dps=-7.) == []        # the 10.9 V drift is no contact
    mon.start('forward', 4.)
    assert _feed(mon, 4., .5, rate_dps=40.) == ['snag']  # scraping a partition end swings it
    mon.start('forward', 5.)
    _feed(mon, 5., .3)
    assert mon.feed(5.31, (-6., 0., G), (0., 0., 0.)) == 'bump'
    mon.start('forward', 6.)                             # spin-up jolt inside the grace time
    assert mon.feed(6.05, (-6., 0., G), (0., 0., 0.)) is None


def test_turn_after_a_reversal_gets_the_gear_slack_as_grace():
    mon = m.ContactMonitor(turn_rate_dps=85.)
    _feed(mon, 0., 1.)
    mon.start('right', 1.)
    assert _feed(mon, 1., .6, rate_dps=0.) == ['turn_stall']    # first turn: as before
    mon.start('left', 2.5)              # 2026-12-31 11:43:59: no yaw until 0.3 s, then ramping
    kinds = _feed(mon, 2.5, .3, rate_dps=0.) + _feed(mon, 2.8, .05, rate_dps=39.)
    assert kinds == []
    mon.start('left', 3.)               # same way again, pinned: fires
    assert _feed(mon, 3., .6, rate_dps=2.) == ['turn_stall']
    mon.start('right', 4.)              # pinned after a reversal: still fires within a 0.6 s pulse
    assert _feed(mon, 4., .6, rate_dps=-2.) == ['turn_stall']


def test_contact_stops_the_pulse_and_backs_off():
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=1., goal=('forward', 1., .45)), .1)
    assert p.step(.1) == ('forward', 'goal_forward')
    assert p.on_contact('bump', .5)
    assert p.command == 'stop'
    assert p.step(.51) == ('reverse', 'contact_bump')
    assert p.until - .51 == pytest.approx(m.REVERSE_M / p.forward_speed)
    q = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(q)
    q.on_check(dict(state='clear', clearance_m=1., goal=('turn', 'left', .5)), .1)
    assert q.step(.1) == ('left', 'goal_turn')
    assert q.on_contact('turn_stall', .4)
    assert q.step(.41) == ('right', 'contact_turn_stall')


def test_pose_after_a_contact_is_less_trusted_until_a_fix():
    p = dict(x_m=.5, y_m=.6, yaw_deg=150., std_m=.06, since_marker_s=20.)
    assert m.after_contact(p, 100., 90.)['std_m'] == pytest.approx(.06 + m.CONTACT_STD_M)   # fix at 80, contact at 90
    assert m.after_contact(dict(p, since_marker_s=5.), 100., 90.)['std_m'] == .06          # fix at 95
    assert m.after_contact(p, 100., None) is p


def test_far_wall_beyond_map_range_counts_as_clear():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 5.]], [[2., 5.], [-2., 5.]], [[-2., 5.], [-2., -2.]]]
    pose = dict(x_m=0., y_m=-1.5, yaw_deg=90., std_m=.03, source='marker', since_marker_s=0.)
    saved, m.SURVEY_REGIONS = m.SURVEY_REGIONS, [(-2., 2., -2., 5.)]
    try:
        out = m.map_corridor(pose, walls, .5)
    finally:
        m.SURVEY_REGIONS = saved
    assert out['state'] == 'clear' and out['clearance_m'] == pytest.approx(m.MAP_MAX_RANGE_M, abs=.2)


def test_route_is_reused_while_the_robot_stays_on_it():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]],
             [[0., -2.], [0., .8]]]
    g = m.GoalPlanner(walls, point=(1.2, -1.))
    route, miss = g.plan((-1.2, -1.))
    calls = []
    search = g._search
    g._search = lambda *a: calls.append(1) or search(*a)
    on = route[len(route) // 3]
    again, miss2 = g.plan((on[0] + .02, on[1]))
    assert not calls and again[-1] == route[-1] and miss2 == miss
    g.plan((on[0] + .3, on[1] + .3))            # off the route: a new search
    assert calls
    calls.clear()
    g.block_ahead((-1.2, -1., 0.))               # the grid changed: a new search
    g.plan((-1.2, -1.))
    assert calls


def test_point_goal_with_an_arrival_heading_turns_to_it_on_the_spot():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    assert m.parse_goals('0.5:0.2,1:-1:90', {}) == [('point', (.5, .2)), ('point', (1., -1., 90.))]
    g = m.GoalPlanner(walls, point=(.5, .2), heading_deg=90.)
    assert g.advise((.5, .2, 0.))[:2] == ('turn', 'left')
    assert g.advise((.5, .2, math.radians(-170.)))[:2] == ('turn', 'right')
    assert g.advise((.5, .2, math.radians(85.)))[0] == 'done'
    g.set_goal(point=(.5, .2))                       # no heading: done on arrival
    assert g.advise((.5, .2, 0.))[0] == 'done'


def test_heading_hold_turns_back_when_a_forward_pulse_drifts():
    h = m.HeadingHold()
    assert h.command('forward', 0.) == 'forward'
    for _ in range(10):                    # drifting right at 50 deg/s for 0.1 s: -5 deg
        h.feed(.01, -50.)
    assert h.command('forward', 1.) == 'left'
    assert h.command('forward', 1.05) == 'forward'      # settling after the tick
    assert h.command('forward', 1.35) == 'left'         # still -5: another tick
    h.feed(.1, 80.)                                     # +3: inside the dead band
    assert h.command('forward', 1.7) == 'forward'
    h.feed(.05, 80.)                                    # +7: correct to the right
    assert h.command('forward', 2.1) == 'right'
    assert h.command('left', 3.) == 'left'              # other commands pass through
    assert h.ticks == 3
    h.start()
    assert h.command('forward', 4.) == 'forward' and h.yaw == 0.


def test_heading_hold_ticks_are_no_side_snag():
    c = m.ContactMonitor()
    up = (0., 0., 9.8)
    for i in range(20):
        c.feed(i * .01, up, (0., 0., 0.))
    c.start('forward', .2)
    c.hold_turn_t = 1.
    fired = [c.feed(1. + i * .01, up, (0., 0., math.radians(80.))) for i in range(20)]
    assert not any(fired)


def test_planner_routes_round_obstacle_points_the_camera_saw():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = m.GoalPlanner(walls, point=(1., 0.))
    straight, _ = g.plan((-1., 0.))
    assert max(abs(p[1]) for p in straight) < .05
    seen = [(lat / 100., .5 + fwd / 100.) for lat in range(-12, 13, 2) for fwd in (0, 2)]
    assert g.mark_seen((-1., 0., 0.), seen) > 0
    around, miss = g.plan((-1., 0.))
    assert miss < .05
    assert max(abs(p[1]) for p in around if -.65 < p[0] < -.35) > .2
    assert g.clear_marks() and not g.clear_marks()
    assert max(abs(p[1]) for p in g.plan((-1., 0.))[0]) < .05


def test_drop_last_marks_undoes_only_the_newest_marks():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = m.GoalPlanner(walls, point=(1., 0.))
    box = [(lat / 100., .5 + fwd / 100.) for lat in range(-12, 13, 2) for fwd in (0, 2)]
    g.mark_seen((-1., 0., 0.), box)
    old = int((g.extra > 0).sum())
    g.mark_seen((-1., 0., 0.), [(.6, .5), (-.6, .5), (0., .5)])   # two new cells, one already marked
    assert int((g.extra > 0).sum()) == old + 2
    assert g.drop_last_marks() == 2 and int((g.extra > 0).sum()) == old
    assert g.drop_last_marks() == 0


def test_assess_lists_obstacle_points_for_marking():
    # a box face 0.45 m ahead, 10 cm wide, 3-12 cm high (camera 0.103 m up, level)
    pts = [(x / 100. + .03, .103 - h / 100., .45) for x in range(-5, 6) for h in range(3, 13)]
    r = m.assess(pts, .103, .03, .5, 0.)
    assert r['state'] == 'blocked'
    assert r['obstacle_xz'] and all(abs(a) <= .06 and abs(b - .46) < .03 for a, b in r['obstacle_xz'])


def test_planner_lists_its_marks_as_map_points():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = m.GoalPlanner(walls, point=(1., 0.))
    assert g.marks_xy() == []
    g.mark_seen((0., 0., 0.), [(0., .5)])
    (x, y), = g.marks_xy()
    assert abs(x - .5) <= .02 and abs(y) <= .02


def _floor_scene(box_from_m=None, tape_at_m=None):
    """Speckled grey floor seen by a level camera 0.103 m up; a brown box face from a depth
    or a blue tape strip across the floor."""
    import cv2
    rng = np.random.default_rng(1)
    img = np.clip(rng.normal(150, 6, (240, 320, 3)), 0, 255).astype(np.uint8)
    p = [200., 0., 160., 0., 0., 200., 120., 0., 0., 0., 1., 0.]
    row = lambda z: int(200 * .103 / z + 120)
    if box_from_m:
        img[:row(box_from_m), 100:260] = (60, 110, 160)
    if tape_at_m:
        img[row(tape_at_m + .03):row(tape_at_m), :] = (200, 80, 30)
    return img, p


def test_floor_end_finds_a_plain_box_and_ignores_floor_tape():
    img, p = _floor_scene()
    assert m.floor_end(img, p, .103, 0., .0) is None
    img, p = _floor_scene(box_from_m=.66)
    r = m.floor_end(img, p, .103, 0., .0)
    assert abs(r['end_m'] - .66) <= .03 and r['marks']
    assert all(-.32 <= a <= .32 and abs(b - .67) < .04 for a, b in r['marks'])
    img, p = _floor_scene(tape_at_m=.6)
    assert m.floor_end(img, p, .103, 0., .0) is None


def test_floor_end_ignores_a_slow_glare_fade():
    # school 2026-12-16 02:37: a reflected wall brightens the floor gradually from ~0.5 m
    img, p = _floor_scene()
    img = img.astype(float)
    h = img.shape[0]
    ramp = np.clip((np.arange(h)[::-1] - (h - 200)) * .5, 0, 90)[:, None, None]   # rows above: brighter
    img = np.clip(img + ramp, 0, 255).astype(np.uint8)
    assert m.floor_end(img, p, .103, 0., .0) is None


def test_planner_routes_round_the_other_robot_and_keeps_its_own_spot_free():
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = m.GoalPlanner(walls, point=(1., 0.))
    assert g.set_peer([dict(x=0., y=0., radius_m=.22)], [(-1., 0.)], keep_clear=(-1., 0.))
    assert not g.set_peer([dict(x=0., y=0., radius_m=.22)], [(-1., 0.)], keep_clear=(-1., 0.))   # same
    route, miss = g.plan((-1., 0.))
    assert miss < .05
    assert all(math.hypot(x, y) > .22 + g.RADIUS_M - .03 for x, y in route)
    assert g.set_peer([], [])
    assert max(abs(p[1]) for p in g.plan((-1., 0.))[0]) < .05


def test_route_conflict_with_the_peer_route_and_body():
    route = [(x / 10., 0.) for x in range(0, 30)]          # straight east, 3 m
    assert m.route_conflict(route, [], []) is None
    crossing = [(0.6, y / 10.) for y in range(-10, 11)]   # the peer crosses 0.6 m ahead
    assert m.route_conflict(route, [], crossing) == pytest.approx(.1, abs=.05)
    far = [(2.5, y / 10.) for y in range(-10, 11)]        # crossing beyond the 1 m look-ahead
    assert m.route_conflict(route, [], far) is None
    assert m.route_conflict(route, [dict(x=.9, y=.3, radius_m=.22)], []) is not None
    assert m.route_conflict(route, [dict(x=.9, y=1., radius_m=.22)], []) is None


def test_policy_stands_while_yielding():
    p = m.Policy(settle_s=0.)
    ready(p)
    p.on_check(dict(state='clear', clearance_m=None, goal=('wait', .3)), .1)
    p.on_status(OK, .2); p.on_image(.2)
    assert p.step(.2) == ('stop', 'yield') and p.counts['yield'] == 1
    assert p.step(.3) == ('stop', 'waiting_for_view')


def test_marks_expire_and_a_swipe_patch_sits_on_its_side():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        g.block_ahead((.6, .6, 0.), distance_m=.2, width_m=.16, right_m=.1)   # facing +x: right is -y
        ys = [g.y0 + (r + .5) * g.GRID_M for r, _ in zip(*np.nonzero(g.extra))]
        assert max(ys) < .6 and min(ys) < .45
        assert not g.expire_marks(now=m.monotonic())
        assert g.expire_marks(now=m.monotonic() + m.MARK_KEEP_S + 1) and not g.extra.any()
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def test_wall_marks_keep_near_floor_line_points_only():
    pts = np.array([[.05, .3], [.1, .32], [.9, .3], [0., 1.5]])
    assert m.wall_marks(pts, 0., .5) == [(.04, .3), (.1, .32)]
    assert m.wall_marks(np.zeros((0, 2)), 0., .5) == []


def test_depth_marks_skip_points_on_map_walls():
    walls = [((1., -1.), (1., 1.))]                      # a wall 1 m ahead of a robot facing +x
    pts = [(0., .95), (0., .6), (.3, .5)]
    assert m.depth_off_walls((0., 0., 0.), pts, walls) == [(0., .6), (.3, .5)]


def test_assess_reports_depth_cells_of_a_box_beside_the_way():
    rng = np.random.default_rng(0)
    floor = np.column_stack((rng.uniform(-.5, .5, 4000), np.full(4000, .103), rng.uniform(.4, 1.5, 4000)))
    box = np.column_stack((rng.uniform(.25, .35, 600), rng.uniform(.0, .08, 600), rng.uniform(.6, .62, 600)))
    a = m.assess(np.vstack([floor, box]), .103, 0., .5, 0.)
    assert a['depth_xz'] and all(.2 <= lat <= .4 and .55 <= fwd <= .66 for lat, fwd in a['depth_xz'])


class _Args:
    check_distance, camera_height, camera_pitch = .5, .103, 1.
    partition_height, wall_scale, no_floor_end = .2, 1., False
    stereo_highpass, near_guard = 0., False


def _image():
    return dict(stereo=dict(state='blocked', clearance_m=np.float64(.41), obstacle_xz=[(.1, .4)],
                            depth_xz=[(np.float64(.05), .45)], turn_hint='left', side_points=[3, 9]),
                wall_pts=np.array([[.0, .9], [.1, .95]]), floor_end=dict(end_m=.42, marks=[(0., .42)]),
                wall_error=None, ms=dict(stereo=50, wall=10))


def test_laptop_check_round_trip_gives_hashable_marks():
    r = m.offload_result(m.offload_message(_image(), 10.5, 10.51, _Args()), _Args())
    assert r['stereo']['state'] == 'blocked' and r['stereo']['clearance_m'] == .41
    assert set(r['stereo']['obstacle_xz']) | set(r['floor_end']['marks']) == {(.1, .4), (0., .42)}
    assert r['wall_pts'].shape == (2, 2) and m.wall_corridor(r['wall_pts'], 0., .5)['state'] in ('clear', 'unknown')
    assert (r['left_stamp'], r['right_stamp']) == (10.5, 10.51)


def test_laptop_check_with_other_parameters_is_refused():
    other = _Args()
    other.check_distance = .6
    text = m.offload_message(_image(), 1., 1., other)
    try:
        m.offload_result(text, _Args())
    except ValueError as error:
        assert 'check_distance' in str(error)
    else:
        raise AssertionError('accepted')


def test_pick_offload_takes_newest_fresh_result_for_held_frames():
    frames = dict(left=[(1., 10., 'L1'), (2., 10.5, 'L2')], right=[(1.01, 10., 'R1'), (2.01, 10.5, 'R2')])
    res = [dict(left_stamp=1., right_stamp=1.01), dict(left_stamp=2., right_stamp=2.01)]
    r, left, right = m.pick_offload(res, frames, now=10.7, last=None)
    assert r is res[1] and left[2] == 'L2' and right[2] == 'R2'
    assert m.pick_offload(res, frames, now=10.7, last=2.) is None           # already checked
    assert m.pick_offload(res, frames, now=10.5 + m.LAPTOP_MAX_AGE_S + .2, last=None) is None   # frames too old
    assert m.pick_offload([dict(left_stamp=3., right_stamp=3.01)], frames, 10.7, None) is None  # not held


def test_block_ahead_of_a_map_blocked_route_sends_it_round_the_other_side():
    # 2026-12-16 home run: route up beside the box toward the wall, map check said blocked.
    import json
    walls = json.load(open(Path(__file__).resolve().parents[1] / 'scripts' / 'home_room_walls.json'))['walls']
    g = m.GoalPlanner(walls, point=(1.8, .75))
    for x in np.arange(.85, 1.25, .02):
        for y in np.arange(.5, 1., .02):
            g.extra[g.cell(x, y)] = 255
    g._inflate()
    up, _ = g.plan((.62, 1.))
    assert max(p[1] for p in up) > 1.15
    g.block_ahead((.62, 1., math.radians(55)), distance_m=.33)
    down, miss = g.plan((.62, 1.))
    assert miss < .05 and min(p[1] for p in down) < .35


def test_search_turns_wait_for_a_steady_look_and_have_their_own_budget():
    # 2026-12-16 02:48: a 0.2 s settle gave the localizer no steady second; 02:33: search
    # turns counted as no_clear_way turns gave the goal up after 13.
    p = m.Policy(settle_s=0., turn_settle_s=0.)
    ready(p)
    p.on_check(dict(state='unknown', clearance_m=None, goal=('search',)), .1)
    p.on_status(OK, .2); p.on_image(.2)
    assert p.step(.2) == ('stop', 'look')
    t = m.SEARCH_LOOK_S + .3
    p.on_check(dict(state='unknown', clearance_m=None, goal=('search',)), t - .1)
    p.on_status(OK, t); p.on_image(t)
    assert p.step(t)[1] == 'search'
    assert p.turns == 0 and p.search_turns == 1


def test_views_taken_while_turning_are_not_judged():
    pulses = [(10., 'forward', 1.), (11.2, 'left', .3), (12., 'forward', .5)]
    assert not m.taken_while_turning(pulses, 10.5)
    assert m.taken_while_turning(pulses, 11.3)
    assert m.taken_while_turning(pulses, 11.6)        # settle after the turn
    assert not m.taken_while_turning(pulses, 11.8)
    assert not m.taken_while_turning(pulses, 12.2)
    assert not m.taken_while_turning([], 1.)


def test_forward_steps_that_do_not_move_the_robot_count_as_a_contact():
    # 2026-12-16 03:11:53-03:12:45: 0.4 m steps against a box, marker fixes 3-7 cm apart
    pulses = [(10., 'forward', 2.7), (13., 'left', .2)]
    assert m.no_progress((9., 1.97, .07), (14., 1.99, .05), pulses, .15) == (.405, .028)
    assert m.no_progress((9., 1.97, .07), (14., 2.33, .12), pulses, .15) is None     # moved
    assert m.no_progress((9., 1.97, .07), (14., 1.97, .07), [(10., 'left', 2.)], .15) is None
    p = m.Policy(settle_s=0.)
    ready(p)
    assert p.on_no_progress(1.) and p.contact == ('no_progress', 'forward')
    assert not p.on_no_progress(1.1)


def test_floor_line_finds_a_box_foot_not_a_glare_fade_and_drops_points_under_it():
    img, p = _floor_scene(box_from_m=.66)
    line = m.floor_line(img, p, .103, 0., 0.)
    ahead = [z for _, _, x, z in line if abs(x) < .1]
    assert ahead and abs(np.median(ahead) - .66) < .05
    assert m.floor_line_cells(line)
    img, p = _floor_scene()
    img = img.astype(float)
    h = img.shape[0]
    ramp = np.clip((np.arange(h)[::-1] - (h - 200)) * .5, 0, 90)[:, None, None]
    assert not [q for q in m.floor_line(np.clip(img + ramp, 0, 255).astype(np.uint8), p, .103, 0., 0.) if q[3] < 1.]
    line = [(u, 200, 0., .7) for u in range(100, 141, 4)]
    rows, cols = np.array([90., 110., 110.]), np.array([60., 60., 100.])
    assert list(m.below_floor_line(rows, cols, line)) == [False, True, False]


def test_floor_line_skips_floor_reflections_and_dark_patches():
    # 2026-12-16 16:48 run: dark furniture mirrored in the glossy floor under its own foot, and
    # dark floor patches with floor beyond, went on the map as obstacles within 1 m.
    img, p = _floor_scene()
    row = lambda z: int(200 * .103 / z + 120)
    wall = img.copy()
    wall[:row(1.4), :] = (235, 235, 235)                                 # white wall from 1.4 m
    refl = wall.copy()
    refl[row(1.4):row(.7), 100:260] = (img[row(1.4):row(.7), 100:260] * .6).astype(np.uint8)
    line = m.floor_line(refl, p, .103, 0., 0.)
    assert not [q for q in line if q[3] < 1.]                           # not the reflection's edge
    ahead = [z for _, _, x, z in line if abs(x) < .1]
    assert ahead and abs(np.median(ahead) - 1.4) < .1                   # the wall foot above it
    patch = wall.copy()
    patch[row(.8):row(.6), 100:260] = (img[row(.8):row(.6), 100:260] * .6).astype(np.uint8)
    assert not [q for q in m.floor_line(patch, p, .103, 0., 0.) if q[3] < 1.]
    img, p = _floor_scene(box_from_m=.66)                               # a real box still counts
    assert [q for q in m.floor_line(img, p, .103, 0., 0.) if q[3] < 1.]


def test_marks_seen_as_open_floor_twice_are_cleared():
    walls, markers = _room()
    try:
        g = m.GoalPlanner(walls, markers['23'])
        pose = (.64, .66, 0.)
        g.mark_seen(pose, [(0., .7)])                       # a mark 0.7 m ahead
        g.block_ahead((.64, .66, math.pi), distance_m=.3)    # a bump mark behind: stays
        bumps = int(g.sticky.sum())
        line = [(0, 0, lat / 100., 1.2) for lat in range(-10, 11, 2)]   # floor seen to 1.2 m
        assert g.clear_seen(pose, line) == 0                 # once: kept
        assert g.clear_seen(pose, line) == 1                 # twice: gone
        assert int((g.extra > 0).sum()) == bumps
        g.mark_seen(pose, [(0., .7)])
        near = [(0, 0, lat / 100., .75) for lat in range(-10, 11, 2)]   # floor ends at the mark
        assert g.clear_seen(pose, near) == 0 and g.clear_seen(pose, near) == 0
    finally:
        m.SURVEY_REGIONS = [m.ROOM_BOUNDS]


def _box_points(pose, centre, half=.08, step=.04):
    """depth_xz-style points (right +, forward) of a square object at map centre, seen from pose."""
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    out = []
    for dx in np.arange(-half, half + 1e-9, step):
        for dy in np.arange(-half, half + 1e-9, step):
            wx, wy = centre[0] + dx - x, centre[1] + dy - y
            out.append((round(wx * s_ - wy * c, 3), round(wx * c + wy * s_, 3)))
    return out


def test_moving_tracker_standing_box_while_driving():
    tr = m.MovingTracker()
    for k in range(12):                       # robot drives toward a box 0.9 m ahead at 0.12 m/s
        pose = (.12 * k * .1, 0., 0.)
        moving = tr.update(k * .1, pose, _box_points(pose, (.9, 0.)))
        assert not moving


def test_moving_tracker_person_crossing():
    tr = m.MovingTracker()
    pose = (0., 0., 0.)
    seen = []
    for k in range(12):                       # something crosses 0.7 m ahead at 0.4 m/s, right to left
        seen = tr.update(k * .1, pose, _box_points(pose, (.7, -.25 + .04 * k)))
    assert len(seen) == 1 and seen[0]['v'][1] > .25
    robots = m.MovingTracker.as_robots(seen)
    assert m.route_conflict([(0., 0.), (.3, 0.), (.6, 0.), (.9, 0.)], robots, []) is not None
    left = m.drop_moving(_box_points(pose, (.7, .2)) + [(.0, .95)], pose, seen)
    assert left == [(.0, .95)]


def test_moving_tracker_frozen_after_wait():
    tr = m.MovingTracker()
    pose = (0., 0., 0.)
    for k in range(12):
        seen = tr.update(k * .1, pose, _box_points(pose, (.7, -.25 + .04 * k)))
    tr.freeze(seen)
    assert not tr.update(1.2, pose, _box_points(pose, (.7, .23)))


def test_camera_marks_get_more_room_than_walls():
    walls, markers = _room()
    g = m.GoalPlanner(walls, markers['23'])
    pose = (.6, .6, 0.)                       # a mark 0.5 m straight ahead
    g.mark_seen(pose, [(0., .5)])
    mx, my = .6 + .5, .6
    gap = m.ROBOT_RADIUS_M + g.CAMERA_MARK_GAP_M
    assert g.blocked[g.cell(mx, my + gap - .03)]
    assert not g.blocked[g.cell(mx, my + gap + .03)]
    assert gap > g.RADIUS_M


def test_clear_near_drops_a_walkers_marks_but_not_bumps():
    walls, markers = _room()
    g = m.GoalPlanner(walls, markers['23'])
    g.mark_seen((.6, .6, 0.), [(0., .5)])      # feet marked at (1.1, 0.6) before known to move
    g.mark_seen((.6, .6, 0.), [(.3, .5)])      # something else at (1.1, 0.3)
    far = g.cell(1.1, .3)
    assert g.extra[g.cell(1.1, .6)] and g.extra[far]
    assert g.clear_near([(1.1, .6)], .12) > 0
    assert not g.extra[g.cell(1.1, .6)] and g.extra[far]


def test_marks_seen_once_go_after_20_s_standing_ones_stay(monkeypatch):
    walls, markers = _room()
    g = m.GoalPlanner(walls, markers['23'])
    clock = [100.]
    monkeypatch.setattr(m, 'monotonic', lambda: clock[0])
    g.mark_seen((.6, .6, 0.), [(0., .5)])        # a box at (1.1, 0.6), seen ...
    g.mark_seen((.6, .6, 0.), [(.4, .5)])        # feet at (1.1, 0.2), seen once
    clock[0] = 101.5
    g.mark_seen((.6, .6, 0.), [(.01, .5)])       # ... and again 1.5 s later, about the same place
    box, feet = g.cell(1.1, .6), g.cell(1.1, .2)
    clock[0] = 130.
    assert g.expire_marks()
    assert g.extra[box] and not g.extra[feet]


def test_points_on_the_peer_robot_are_not_marked():
    pose = (0., 0., 0.)                             # facing +x
    robots = [dict(x=1.0, y=0.0, radius_m=.2)]
    pts = [(0., .9), (.0, 1.15), (.8, 1.0)]         # on it, on it (pose 15 cm off), far to the right
    assert m.drop_near_robots(pts, pose, robots) == [(.8, 1.0)]
    assert m.drop_near_robots(pts, pose, []) == pts


def test_moving_tracker_slow_checks_person_crossing():
    tr = m.MovingTracker()
    pose = (0., 0., 0.)
    seen, t_seen = [], None
    for k in range(6):                        # 3 checks a second, crossing 0.7 m ahead at 0.3 m/s
        seen = tr.update(k / 3., pose, _box_points(pose, (.7, -.3 + .1 * k)))
        if seen and t_seen is None:
            t_seen = k / 3.
    assert t_seen is not None and t_seen <= 1.4


def test_moving_tracker_slow_checks_standing_box():
    tr = m.MovingTracker()
    pose = (0., 0., 0.)
    for k in range(15):                       # a box with 2 cm of jitter, 3 checks a second
        assert not tr.update(k / 3., pose, _box_points(pose, (.7, .02 * (k % 2))))


def test_moving_tracker_two_views_a_second_fast_walker():
    tr = m.MovingTracker()
    pose = (0., 0., 0.)
    caught = False
    for k in range(5):                        # 2 views a second, crossing 0.8 m ahead at 0.8 m/s
        caught |= bool(tr.update(k * .5, pose, _box_points(pose, (.8, -.6 + .4 * k))))
    assert caught


def test_peer_still_counts_from_its_last_move():
    st = {}
    r = [dict(x=1., y=1., yaw_deg=0.)]
    assert m.peer_still_s(st, 0., r) == 0.
    assert m.peer_still_s(st, 3., [dict(x=1.02, y=1., yaw_deg=3.)]) == 3.
    assert m.peer_still_s(st, 5., [dict(x=1., y=1., yaw_deg=30.)]) == 0.      # turned in place
    assert m.peer_still_s(st, 6., [dict(x=1.2, y=1., yaw_deg=30.)]) == 0.     # drove
    assert m.peer_still_s(st, 10.5, [dict(x=1.2, y=1., yaw_deg=30.)]) == 4.5
    assert m.peer_still_s(st, 11., []) == 0.


def test_skipped_laptop_results_are_listed_for_the_tracker():
    res = [dict(left_stamp=s_, right_stamp=s_ + .001) for s_ in (1., 2., 3., 4.)]
    frames = {'left': [(s_, s_ + .1, None) for s_ in (1., 2., 3., 4.)],
              'right': [(s_ + .001, s_ + .12, None) for s_ in (1., 3., 4.)]}   # pair 2 lost its right frame
    out = m.skipped_offload(res, frames, 1., 4.)
    assert [round(t, 2) for t, _ in out] == [3.1]


def test_far_specks_are_dropped_near_ones_and_groups_kept():
    cells = [(.0, .8), (.2, .3),                             # far speck, near speck
             (-.2, .9), (-.16, .9), (-.12, .9), (-.12, .94)] # a foot
    assert m.drop_specks(cells) == sorted([(.2, .3), (-.2, .9), (-.16, .9), (-.12, .9), (-.12, .94)])


def test_route_conflict_lets_us_back_off_a_peer_we_are_already_near():
    tb = [dict(x=0., y=0., radius_m=.22)]
    # Outside its zone, a route into it meets it.
    assert m.route_conflict([(1., 0.), (.6, 0.), (.4, 0.)], tb, []) is not None
    # Inside the zone (0.4 m), moving away is free; closing in is not.
    assert m.route_conflict([(.4, 0.), (.5, 0.), (.7, 0.)], tb, []) is None
    assert m.route_conflict([(.4, 0.), (.35, 0.)], tb, []) is not None


def test_gyro_smeared_uses_mean_rate_before_the_pair():
    gyro = [(9.8, 5.), (9.9, 80.), (9.95, 90.), (10., 70.)]
    mean, smeared = m.gyro_smeared(gyro, 10.)
    assert smeared and 70 < mean < 90
    assert m.gyro_smeared([(9.9, 10.), (10., 20.)], 10.)[1] is False
    assert m.gyro_smeared([], 10.) == (None, False)


def test_side_spots_are_across_the_facing_and_pick_skips_walls_and_robots():
    a, b = m.side_spots((0., 0.), 0., .6)                     # facing +x: left is +y
    assert a == pytest.approx((0., .6)) and b == pytest.approx((0., -.6))
    walls = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]],
             [[-1., .6], [1., .6]]]                           # a wall through the left spot
    g = m.GoalPlanner(walls, point=(0., 0.))
    robot = [dict(x=0., y=0., radius_m=.22)]
    assert m.pick_side_spot(g, (0., 0.), 0., robot, (1., 1.)) == (0., -.6)
    other = robot + [dict(x=0., y=-.7, radius_m=.22)]         # the right one is taken too
    assert m.pick_side_spot(g, (0., 0.), 0., other, (1., 1.)) is None
    open_walls = walls[:4]
    g2 = m.GoalPlanner(open_walls, point=(0., 0.))
    assert m.pick_side_spot(g2, (0., 0.), 0., robot, (0., 1.5)) == (0., .6)   # nearer to us first
    g2.set_goal(point=(0., .6), heading_deg=0.)
    path, miss = g2.plan((1.5, 0.))
    assert miss < .05


def test_arrival_faces_the_points_marker_not_the_fixed_heading():
    box = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = m.GoalPlanner(box, point=(0., 0.), heading_deg=90., face_xy=(0., .8))
    # stopped 18 cm left of the point, on the fixed 90 deg heading: the marker is 13 deg right
    adv = g.advise((-.18, 0., math.radians(90.)))
    assert adv[0] == 'turn' and adv[1] == 'right'
    assert g.advise((-.18, 0., math.atan2(.8, .18)))[0] == 'done'
    g.set_goal(point=(0., 0.), heading_deg=90.)                  # no marker: the heading as before
    assert g.advise((-.18, 0., math.radians(90.)))[0] == 'done'


def test_same_spots_holds_a_detour_only_while_the_peer_stays_put():
    r = [dict(x=2.094, y=.26)]
    assert m.same_spots([(2.1, .27)], r)
    assert not m.same_spots([(2.2, .26)], r)          # it moved 10 cm: judge again
    assert not m.same_spots(None, r) and not m.same_spots([], r)
    assert not m.same_spots([(2.1, .27)], r + [dict(x=0., y=0.)])


def test_caution_ahead_needs_a_recent_mark_near_and_ahead():
    marks = [(100., 1.7, -0.47)]
    axle = (1.77, -0.9, math.radians(80))
    assert m.caution_ahead(axle, marks, 110.)
    assert not m.caution_ahead(axle, marks, 100. + m.CAUTION_KEEP_S + 1)       # too old
    assert not m.caution_ahead((1.77, -0.9, math.radians(-100)), marks, 110.)   # behind
    assert not m.caution_ahead((0.5, -0.9, math.radians(0)), marks, 110.)       # too far


def test_caution_caps_the_forward_step_and_stops_extension():
    p = m.Policy(duration_s=60, continuous=True)
    p.begin(0.)
    p.on_status(dict(battery_voltage=12.), 0.)
    p.on_image(1.)
    p.on_check(dict(state='clear', clearance_m=None, source='map', goal=('forward', 2., 0.), caution=True), 1.)
    cmd, why = p.step(1.)
    assert cmd == 'forward'
    assert p.until - 1. <= m.CAUTION_STEP_M / p.forward_speed + 1e-6
    p.on_check(dict(state='clear', clearance_m=None, source='map', goal=('forward', 2., 0.), caution=True), 1.2)
    p.on_status(dict(battery_voltage=12.), 1.3)
    p.on_image(1.3)
    assert p._continue_s(1.3) is None


def test_face_spread_flags_a_flat_view_only():
    flat = np.full((480, 640), 120, np.uint8) + np.linspace(0, 30, 640).astype(np.uint8)[None, :]
    room = np.full((480, 640), 200, np.uint8)
    room[300:] = 90                      # floor darker than the wall
    room[200:260, 100:200] = 20          # a marker / dark cupboard
    assert m.face_spread(flat) < m.FACE_RANGE
    assert m.face_spread(room) >= m.FACE_RANGE


def test_moving_tracker_does_not_compare_across_a_turn():
    tr = m.MovingTracker()
    box = [(0., .6), (.03, .6), (-.03, .6), (0., .63)]
    tr.update(0., (0., 0., 0.), box)
    tr.update(.5, (0., 0., 0.), box)
    # after a turn the pose yaw is off: the same box shows up 0.2 m aside
    moved = [(r + .2, f) for r, f in box]
    for k in range(6):
        out = tr.update(1. + .4 * k, (0., 0., 0.), moved, since=.9)
    assert not out and not any(t['moving'] for t in tr.tracks)


def test_moving_tracker_keeps_a_view_taken_inside_the_turn_settle():
    tr = m.MovingTracker()
    box = [(0., .6), (.03, .6), (-.03, .6), (0., .63)]
    tr.update(0., (0., 0., 0.), box)
    tr.update(.5, (0., 0., 0.), box, since=.8)      # turn end + settle after this view: no IndexError
    assert tr.tracks and tr.tracks[0]['hist'][-1][0] == .5


def test_route_keeps_farther_off_camera_marks_where_the_room_allows():
    walls = [((-1., -1.), (3., -1.)), ((3., -1.), (3., 2.)), ((3., 2.), (-1., 2.)), ((-1., 2.), (-1., -1.))]
    g = m.GoalPlanner(walls, point=(2.5, .5))
    for x in np.arange(1.1, 1.31, .02):
        for y in np.arange(.4, .61, .02):
            g.extra[g.cell(x, y)] = 255
    g._inflate()
    route, miss = g.plan((0., .5))
    assert miss <= g.REACHED_M
    d = min(math.hypot(px - x, py - y) for px, py in route for x in (1.1, 1.3) for y in (.4, .6))
    assert d >= .4


def test_check_error_stops_and_waits_for_a_fresh_view():
    p = m.Policy(settle_s=.3)
    ready(p)
    view(p, 'clear', .35)
    p.on_status(OK, .4); p.on_image(.4)
    assert p.step(.4)[0] == 'forward'
    p.on_check_error(.45)
    assert not p.ended and p.command == 'stop' and p.check is None
    p.on_status(OK, .5); p.on_image(.5)
    assert p.step(.5) == ('stop', 'waiting_for_view')
    view(p, 'clear', .9)
    p.on_status(OK, 1.); p.on_image(1.)
    assert p.step(1.)[0] == 'forward'


def test_bridge_resumes_only_runs_that_died_on_an_error():
    import nano_patrol_bridge as b
    assert b.drive_crashed(None) and b.drive_crashed('check_error')
    assert not b.drive_crashed('goal_reached') and not b.drive_crashed('interrupted')
    assert not b.drive_crashed('goal_skipped_timeout')


def test_planner_leaves_the_padded_disk_of_a_parked_robot():
    c = [(-1., -2.), (3., -2.), (3., 2.), (-1., 2.)]
    walls = [[c[i], c[(i + 1) % 4]] for i in range(4)]
    p = m.GoalPlanner(walls, point=(2.4, 1.), heading_deg=90.)
    p.set_peer([{'x': .5, 'y': -1.43}], [])
    start = (.654, -1.074)          # 0.39 m from its centre: inside the padded disk's core
    route, miss = p.plan(start)
    assert miss <= p.REACHED_M
    assert math.hypot(route[3][0] - .5, route[3][1] + 1.43) > math.hypot(start[0] - .5, start[1] + 1.43)


def test_routes_keep_wide_of_another_robot_where_the_room_allows():
    c = [(-1., -2.), (3., -2.), (3., 2.), (-1., 2.)]
    walls = [[c[i], c[(i + 1) % 4]] for i in range(4)]
    p = m.GoalPlanner(walls, point=(2.5, 0.), heading_deg=0.)
    p.set_peer([{'x': 1., 'y': .1}], [])
    route, miss = p.plan((-.5, 0.))
    assert miss <= p.REACHED_M
    assert min(math.hypot(x - 1., y - .1) for x, y in route) >= p.PEER_WIDE_M - .03


def test_laptop_check_with_other_stereo_filter_is_refused():
    other = _Args()
    other.stereo_highpass, other.near_guard = 20., True
    try:
        m.offload_result(m.offload_message(_image(), 1., 1., other), _Args())
    except ValueError as error:
        assert 'stereo_highpass' in str(error) and 'near_guard' in str(error)
    else:
        raise AssertionError('a laptop check with another stereo filter was accepted')


def test_near_guard_turns_clear_into_unknown_only_when_on():
    import numpy as np
    import stereo_obstacle as so
    g = so.stereo_geometry([930., 0, 270, 0, 0, 930, 240, 0, 0, 0, 1, 0],
                           [930., 0, 270, -93.4, 0, 930, 240, 0, 0, 0, 1, 0], np.eye(3).ravel())
    face = np.full((480, 640, 3), 120, np.uint8)       # one plain colour: a face right in front
    saved = so.NEAR_GUARD
    try:
        so.NEAR_GUARD = False
        assert so.guard_clear({'state': 'clear'}, face, face[:, :, 0], g, .103)['state'] == 'clear'
        so.NEAR_GUARD = True
        out = so.guard_clear({'state': 'clear'}, face, face[:, :, 0], g, .103)
        assert out['state'] == 'unknown' and out['near_fill'] == 'plain_face'
        assert so.guard_clear({'state': 'blocked'}, face, face[:, :, 0], g, .103)['state'] == 'blocked'
    finally:
        so.NEAR_GUARD = saved
