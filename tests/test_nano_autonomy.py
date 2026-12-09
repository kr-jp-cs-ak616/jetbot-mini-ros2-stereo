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
    p.on_status(dict(battery_voltage=10.8), .1)
    assert p.step(.1) == ('stop', 'battery 10.80 V')
    p = m.Policy(status_timeout_s=1.); ready(p)
    assert p.step(1.5) == ('stop', 'status_stale')
    p = m.Policy(image_timeout_s=1.); ready(p)
    p.on_status(OK, 1.5)
    assert p.step(1.5) == ('stop', 'camera_stale')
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
    r = m.map_corridor(pose(1.25, .9, 90), ROOM, .5)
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
    p.on_status(OK, .9)
    assert p.step(.9) == ('forward', 'pulse')
    p.on_status(OK, 1.11)
    assert p.step(1.11) == ('stop', 'pulse_done')


def test_in_place_turns_do_not_grow_the_map_position_std():
    pose = dict(x_m=.9, y_m=.2, yaw_deg=-85., source='motor', since_marker_s=4., std_m=.15)
    pulses = [(97., 'left', .12), (98., 'right', .12), (99., 'forward', .5)]
    p = m.map_pose(pose, pulses, 100.)
    assert abs(p['std_m'] - (.03 + .05 * .5)) < 1e-9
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
    pose = dict(x_m=.85, y_m=.53, yaw_deg=55., source='motor', since_marker_s=150., std_m=.27)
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
