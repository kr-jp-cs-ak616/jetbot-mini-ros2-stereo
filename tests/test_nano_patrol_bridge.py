import math
import struct

import pytest

import nano_patrol_bridge as b


def test_transform_round_trip():
    t = b.MapTransform(1., -2., 90.)
    x, y, yaw = t.to_server(1., 0., 0.)
    assert (x, y) == pytest.approx((1., -1.)) and yaw == pytest.approx(math.pi / 2)
    assert t.to_nano(x, y, yaw) == pytest.approx((1., 0., 0.))
    assert b.MapTransform.load('/nonexistent').to_server(.3, .4) == pytest.approx((.3, .4, 0.))


def test_stop_reasons_map_to_goal_states():
    assert b.stop_status('goal_reached', False) == ('SUCCEEDED', '')
    assert b.stop_status('no_clear_way', False) == ('ABORTED', 'BLOCKED_NO_PATH')
    assert b.stop_status('battery 10.6 V', False) == ('ABORTED', 'BATTERY_LOW')
    assert b.stop_status('goal_reached', True) == ('ABORTED', 'DRY_RUN')      # motors were off


def test_parse_drive_output():
    assert b.parse_drive_line("08:03:41 stop {'reason': 'goal_reached', 'counts': {}}") == ('stop', 'goal_reached')
    line = '08:03:39 left goal_turn | 앞: clear wall | 위치: -1.066 0.044 imu | 배터리: 11.84'
    assert b.parse_drive_line(line) == ('pose', (-1.066, .044))
    assert b.parse_drive_line('로그: Nano /tmp/x.jsonl') is None


def test_bridge_status_and_align():
    pose = dict(x_m=.1, y_m=.2, yaw_deg=0., std_m=.05, source='imu', since_marker_s=3.)
    assert b.bridge_status(pose, .5) == {'navReady': True, 'localized': True, 'poseQuality': .05}
    assert b.bridge_status(dict(pose, std_m=.4), 5.)['navReady'] is False
    assert b.align_result('START', pose)[0] == 'SUCCEEDED'
    assert b.align_result('START', dict(pose, since_marker_s=30.))[1] == 'MARKER_NOT_FOUND'
    assert b.align_result('END', pose)[1] == 'UNSUPPORTED'


def test_websocket_codec():
    assert b.ws_accept_key('dGhlIHNhbXBsZSBub25jZQ==') == 's3pPLMBiTxaQ9kYGzzhZRbK+xOo='   # RFC 6455 example
    payload = b'{"op":"subscribe"}'
    mask = b'\x01\x02\x03\x04'
    frame = struct.pack('!BB', 0x81, 0x80 | len(payload)) + mask + bytes(p ^ mask[i % 4] for i, p in enumerate(payload))
    buf = [frame]

    def read(n):
        data, buf[0] = buf[0][:n], buf[0][n:]
        return data
    assert b.ws_read_frame(read) == (1, payload, True)
    big = 'x' * 70000
    assert b.ws_frame(big)[:2] == bytes([0x81, 127])
    assert b.to_json_value({'data': b'\x00\xff', 'v': [1.5, float('nan')]}) == {'data': 'AP8=', 'v': [1.5, None]}


def test_teleop_keys_map_to_the_nano_drive_commands():
    assert b.teleop_command(.18, 0.) == (.04, 0.)
    assert b.teleop_command(-.18, 0.) == (-.04, 0.)
    assert b.teleop_command(0., -.9) == (0., -.5)
    assert b.teleop_command(0., 0.) == (0., 0.)


def test_peer_message_drops_points_on_the_nano_and_far_away():
    msg = b.peer_message((1., 2., 0.), [(0., 0.), (0.5, 0.), (5., 5.), (0.51, 0.01)], (0., 0.))
    assert msg['robots'][0]['radius_m'] == b.PEER_RADIUS_M and msg['robots'][0]['x'] == 1.
    assert msg['pts'] == [[0.5, 0.0]]


def test_client_frame_is_masked_and_readable():
    import io
    frame = b.ws_client_frame('{"op":"x"}')
    assert frame[1] & 0x80
    op, payload, fin = b.ws_read_frame(io.BytesIO(frame).read)
    assert op == 1 and payload == b'{"op":"x"}' and fin


def test_remaining_route_from_the_peer_on_and_empty_at_its_end():
    route = [(x / 100., 0.) for x in range(0, 201)]
    rest = b.remaining_route(route, (1., .05))
    assert rest[0] == [1.0, 0.0] and rest[-1] == [2.0, 0.0] and len(rest) == 11
    assert b.remaining_route(route, (1.9, 0.)) == []


def test_remaining_route_fills_in_long_theta_star_legs():
    rest = b.remaining_route([(0., 0.), (2., 0.), (2., 1.)], (0.5, 0.1))
    assert rest[0] == [0.5, 0.0] and rest[-1] == [2.0, 1.0]
    assert all(math.hypot(q[0] - p[0], q[1] - p[1]) <= .11 for p, q in zip(rest, rest[1:]))


def test_dodge_spot_steps_off_the_peer_route_and_not_toward_its_end():
    import nano_autonomy as na
    box = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = na.GoalPlanner(box, point=(0., 0.))
    route = [(x / 10., 0.) for x in range(-15, 16)]           # the peer drives along y = 0 to (1.5, 0)
    assert b.dodge_spot(g, (0., 1.), route, (-1.5, 0.)) is None   # already clear of it
    spot = b.dodge_spot(g, (0., .05), route, (-1.5, 0.))
    assert spot is not None
    clear = b.PEER_RADIUS_M + b.NANO_RADIUS_M + b.DODGE_MARGIN_M
    assert min(math.hypot(q[0] - spot[0], q[1] - spot[1]) for q in route) >= clear
    assert math.hypot(spot[0], spot[1] - .05) <= .65            # a short step, not across the room
    wall = box + [[[-2., .5], [2., .5]]]                        # no room on the +y side
    g2 = na.GoalPlanner(wall, point=(0., 0.))
    spot2 = b.dodge_spot(g2, (0., .05), route, (-1.5, 0.))
    assert spot2 is not None and spot2[1] < 0


def test_dodge_spot_clears_the_peer_goal_but_not_into_its_view():
    import nano_autonomy as na
    box = [[[-2., -2.], [2., -2.]], [[2., -2.], [2., 2.]], [[2., 2.], [-2., 2.]], [[-2., 2.], [-2., -2.]]]
    g = na.GoalPlanner(box, point=(0., 0.))
    goal = (0., 0.)                                           # the nano stands on the peer's goal
    spot = b.dodge_spot(g, goal, [goal], (-1.5, 0.), end_yaw=0.)   # it will face +x there
    assert spot is not None
    assert math.hypot(*spot) >= b.PEER_RADIUS_M + b.NANO_RADIUS_M + b.DODGE_MARGIN_M + .1
    assert abs(math.degrees(math.atan2(spot[1], spot[0]))) >= b.DODGE_VIEW_DEG
