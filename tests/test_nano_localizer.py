import importlib.util
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
spec = importlib.util.spec_from_file_location('nano_localizer', ROOT / 'scripts/nano_localizer.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
from test_explore_localize import synthetic_observation  # noqa: E402

MARKERS = ROOT / 'docs/markers/map2-markers.json'
RATES = dict(forward=.1, backward=.1, left=90., right=90.)


def test_marker_fix_matches_the_camera_pose():
    cv2 = pytest.importorskip('cv2')
    markers = m.load_markers(MARKERS)
    obs = [synthetic_observation(.61, .84, math.radians(-64), markers[24], cv2) for _ in range(5)]
    fix, reason = m.stable_fix(obs, markers[24])
    assert reason is None
    assert (fix['x'], fix['y']) == pytest.approx((.61, .84), abs=1e-6)
    assert math.degrees(fix['yaw']) == pytest.approx(-64, abs=1e-6)
    assert m.stable_fix(obs[:3], markers[24]) == (None, 'too_few_observations')


def test_tracker_holds_still_turns_in_place_and_resets_on_marker():
    t = m.PoseTracker(RATES)
    t.advance(1.)
    assert t.report(0.)['source'] == 'none'
    t.fix(24, dict(x=.6, y=.8, yaw=0.), now=10.)
    t.set_motion('stop')
    t.advance(5.)
    assert t.pose == (.6, .8, 0.) and t.report(15.)['source'] == 'marker'
    t.set_motion('left')
    for _ in range(10):
        t.advance(.1)
    assert t.pose[:2] == pytest.approx((.6, .8)) and math.degrees(t.pose[2]) == pytest.approx(90.)
    report = t.report(16.)
    assert report['source'] == 'motor' and report['since_marker_s'] == 6.
    assert report['std_m'] > .03
    t.set_motion('forward')
    t.advance(.2)
    assert t.pose[:2] == pytest.approx((.6, .82))
    t.fix(25, dict(x=.45, y=1.03, yaw=0.), now=20.)
    assert t.report(20.)['std_m'] == pytest.approx(.03)


def test_long_status_gaps_are_capped():
    t = m.PoseTracker(RATES)
    t.fix(24, dict(x=0., y=0., yaw=0.), now=0.)
    t.set_motion('forward')
    t.advance(10.)              # Wi-Fi or status gap: integrate at most 0.3 s
    assert t.pose[0] == pytest.approx(.03)


def test_ambiguous_marker_solution_follows_the_tracked_yaw():
    cv2 = pytest.importorskip('cv2')
    anchor = m.load_markers(MARKERS)[24]
    good = synthetic_observation(.99, .41, math.radians(-90), anchor, cv2)
    flip = synthetic_observation(.68, .62, math.radians(-73), anchor, cv2)
    cands = [(.40, good['rotation_vector_rad'], good['center_optical_m']),
             (.45, flip['rotation_vector_rad'], flip['center_optical_m'])]
    assert m.choose_solution(cands, anchor) is None                       # ambiguous, nothing tracked yet
    pick = m.choose_solution(cands, anchor, previous_yaw=math.radians(-70))
    assert math.degrees(pick[3][2]) == pytest.approx(-73, abs=1e-6)
    pick = m.choose_solution(cands, anchor, previous_yaw=math.radians(-88))
    assert math.degrees(pick[3][2]) == pytest.approx(-90, abs=1e-6)
    clear = [(.3, good['rotation_vector_rad'], good['center_optical_m']),
             (1.5, flip['rotation_vector_rad'], flip['center_optical_m'])]
    assert m.choose_solution(clear, anchor)[3][:2] == pytest.approx((.99, .41), abs=1e-6)


def test_vertical_rate_follows_tilted_and_upside_down_mounting():
    up = m.update_up(None, (1.02, -.55, 9.82))                  # BNO055 as mounted, ~6 deg tilt
    w = math.radians(90)
    gyro = tuple(w * u for u in up)                             # turning 90 deg/s about the vertical
    assert m.vertical_rate(gyro, up) == pytest.approx(w)
    down = m.update_up(None, (0., 0., -9.8))                    # board upside down
    assert m.vertical_rate((0., 0., -w), down) == pytest.approx(w)
    assert m.update_up(up, (0., 0., 30.)) == up                 # a bump does not move the vertical


def test_imu_turns_the_heading_and_motor_gives_only_speed():
    t = m.PoseTracker(RATES)
    t.fix(24, dict(x=0., y=0., yaw=0.), now=0.)
    t.set_motion('left')
    w = math.radians(45)                                        # real turn slower than the 90 deg/s rate
    now = 0.
    for _ in range(101):
        t.imu_rate(w, now)
        t.advance(.02, now)
        now += .02
    assert math.degrees(t.pose[2]) == pytest.approx(90., abs=1.)
    assert t.pose[:2] == pytest.approx((0., 0.))
    assert t.report(now)['source'] == 'imu' and t.report(now)['imu']
    t.set_motion('forward')
    t.advance(.2, now)
    assert t.pose[:2] == pytest.approx((0., .02), abs=1e-3)
    assert t.report(now + 1.)['imu'] is False                   # IMU stale: motor turn rates again
    t.set_motion('left')
    t.advance(.1, now + 1.)
    assert math.degrees(t.pose[2]) == pytest.approx(99., abs=1.)


def test_gyro_bias_is_learned_while_stopped_and_not_from_real_turns():
    t = m.PoseTracker(RATES)
    t.fix(24, dict(x=0., y=0., yaw=0.), now=0.)
    bias = math.radians(.3)
    now = 0.
    for _ in range(3000):                                        # 60 s still at 50 Hz
        t.imu_rate(bias, now)
        now += .02
    assert math.degrees(t.gyro_bias) == pytest.approx(.3, abs=.01)
    assert abs(math.degrees(t.pose[2])) < 3.                    # drift held to the learning transient
    yaw = t.pose[2]
    for _ in range(50):                                          # pushed by hand: 30 deg/s while stopped
        t.imu_rate(math.radians(30) + bias, now)
        now += .02
    assert math.degrees(t.pose[2] - yaw) == pytest.approx(30., abs=.5)
    assert math.degrees(t.gyro_bias) == pytest.approx(.3, abs=.01)


def test_bno055_block_decoding():
    spec2 = importlib.util.spec_from_file_location('nano_imu', ROOT / 'scripts/nano_imu.py')
    imu = importlib.util.module_from_spec(spec2)
    spec2.loader.exec_module(imu)
    import struct
    words = [102, -55, 982, 0, 0, 0, 16 * 90, 0, -16, 0, 0, 0, 16384, 0, 0, 0] + [0] * 6
    r = imu.decode(struct.pack('<22h', *words))
    assert r['accel'] == pytest.approx((1.02, -.55, 9.82))
    assert r['gyro'] == pytest.approx((math.radians(90), 0., math.radians(-1)))
    assert r['quat'] == pytest.approx((0., 0., 0., 1.))
    assert imu.DATA_LEN == 44


def test_turn_test_analysis_compares_imu_and_motor(tmp_path):
    spec3 = importlib.util.spec_from_file_location('imu_turn_test', ROOT / 'scripts/imu_turn_test.py')
    tt = importlib.util.module_from_spec(spec3)
    spec3.loader.exec_module(tt)
    log = tmp_path / 'pose.jsonl'
    log.write_text('\n'.join(json.dumps(r) for r in (
        dict(event='marker_fix', time_utc='a', marker_id=24, yaw_deg=-82.),
        dict(event='pose'),
        dict(event='marker_fix', time_utc='b', marker_id=24, yaw_deg=-80., predicted_yaw_deg=-83.,
             imu_turn_deg=359., motion_s=dict(left=4.)))) + '\n')
    (row,) = tt.analyse(log)
    assert row['imu_error_deg'] == -3. and row['motor_turn_deg'] == 352.
    assert row['motor_error_deg'] == pytest.approx(-10.)


def test_gyro_scale_corrects_the_turn():
    t = m.PoseTracker(RATES, gyro_scale=.97)
    t.fix(24, dict(x=0., y=0., yaw=0.), now=0.)
    t.set_motion('left')
    for i in range(101):
        t.imu_rate(math.radians(100), i * .01)
    assert math.degrees(t.imu_turn) == pytest.approx(97.)


def test_std_grows_with_driving_not_with_turns():
    """2026-12-10: re-fixes 0.02-0.04 m off after ~0.26 m forward; turns barely move the robot."""
    t = m.PoseTracker(dict(forward=.13, backward=.13, left=88., right=89.7))
    t.fix(23, dict(x=0., y=0., yaw=0.), 0.)
    t.set_motion('left')
    for _ in range(40):
        t.advance(.1)
    assert t.std() < .06                                 # 4 s of turning
    turned = t.std()
    t.set_motion('forward')
    for _ in range(20):
        t.advance(.1)                                    # 2 s, ~0.26 m
    assert .06 <= t.std() - turned + t.base_std <= .10
    t.fix(23, dict(x=0., y=0., yaw=0.), 9.)
    assert t.std() == t.base_std


def test_localizer_logs_why_a_seen_marker_gave_no_fix():
    src = (ROOT / 'scripts/nano_localizer.py').read_text()
    for reason in ("'at_image_edge'", "'ambiguous_flip'", "'too_far_%.2fm'", "'marker_reject'"):
        assert reason in src


def test_far_fix_starts_less_trusted():
    t = m.PoseTracker(RATES)
    t.fix(25, dict(x=1., y=1., yaw=0., range_m=.8), now=1.)
    assert t.std() == pytest.approx(.03)
    t.fix(25, dict(x=1., y=1., yaw=0., range_m=2.), now=2.)
    assert t.std() == pytest.approx(.06)


def test_seed_starts_odometry_only_without_a_fix():
    t = m.PoseTracker({})
    assert t.seed(.3, .75, 0., 10.) and t.report(11.)['source'] == 'seed'
    t.fix(26, dict(x=1., y=1., yaw=0.), 12.)
    assert not t.seed(0., 0., 0., 13.) and t.report(13.)['x_m'] == 1.


def test_seed_replace_moves_an_earlier_seed_but_never_a_marker_fix():
    t = m.PoseTracker({})
    t.seed(.3, .75, 0., 10.)
    t.pose = (.65, .57, -.05)          # odometry drifted during a run
    assert not t.seed(.3, .75, 0., 11.)
    assert t.seed(.3, .75, 0., 12., replace=True) and t.report(12.)['x_m'] == .3
    t.fix(26, dict(x=1., y=1., yaw=0.), 13.)
    assert not t.seed(.3, .75, 0., 14., replace=True) and t.report(14.)['x_m'] == 1.


def test_fix_that_undoes_an_imu_turn_is_a_stale_frame():
    r = math.radians
    # 2026-12-17 03:19:44: turned -84 deg on the IMU, the marker still said -0.8 deg
    assert m.stale_view(r(-85.0), r(-0.8), -84.1)
    assert m.stale_view(r(75.7), r(-6.9), 82.6)
    # a real correction after a turn, or a small turn, is kept
    assert not m.stale_view(r(-87.9), r(-83.8), -87.1)
    assert not m.stale_view(r(-48.9), r(107.6), 30.)
    assert not m.stale_view(r(-10.), r(0.), -10.)
    assert not m.stale_view(r(-10.), r(0.), None)


def test_far_fix_that_jumps_waits_for_a_second_marker():
    before, fix = (2.45, -0.2, 0.), dict(x=3.115, y=-.223, yaw=0., range_m=2.17)
    assert m.far_jump(fix, 27, before, .1, None, 10.) == 'far_jump'
    assert m.far_jump(dict(fix, range_m=1.4), 27, before, .1, None, 10.) is None     # near: applied
    assert m.far_jump(fix, 27, before, .4, None, 10.) is None                        # lost anyway
    assert m.far_jump(dict(fix, x=2.5), 27, before, .1, None, 10.) is None           # small move
    assert m.far_jump(fix, 28, before, .1, (27, 3.1, -.2, 8.), 10.) is None          # 2 markers agree
    assert m.far_jump(fix, 27, before, .1, (27, 3.1, -.2, 8.), 10.) == 'far_jump'    # same marker


def test_far_fix_is_blended_by_std():
    before = (2., 0., 0.)
    near = dict(x=2.2, y=0., yaw=.1, range_m=1.)
    assert m.blend_far(near, before, .2) is near
    far = m.blend_far(dict(x=2.2, y=0., yaw=.1, range_m=2.5), before, .2)
    assert far['x'] == pytest.approx(2.1) and 0 < far['yaw'] < .1 and far['std_m'] < .2
    t = m.PoseTracker(RATES)
    t.fix(26, far, now=1.)
    assert t.std() == pytest.approx(far['std_m'])


def test_marker_heading_blends_with_the_imu_and_the_position_turns_with_it():
    marker = (2.0, 0.0)
    before = (0.5, 0.0, 0.)                          # 1.5 m in front of the marker, facing it
    # the marker says the heading is 6 deg off: its pose is the true one turned about the marker
    e = math.radians(6.)
    fix = dict(x=2.0 - 1.5 * math.cos(e), y=-1.5 * math.sin(e), yaw=e, range_m=1.5)
    out, w = m.blend_yaw(fix, before, marker, 1.5)
    assert 0. < w < .3
    assert abs(math.degrees(out['yaw'])) < 1.5       # mostly the IMU heading
    assert abs(math.hypot(out['x'] - 2.0, out['y']) - 1.5) < 1e-9   # still 1.5 m from the marker
    assert abs(out['y']) < .04                       # the sideways jump (16 cm) mostly gone
    far, w2 = m.blend_yaw(dict(fix, yaw=math.radians(30.)), before, marker, 1.5)
    assert w2 == 1. and far['yaw'] == math.radians(30.)
    same, w3 = m.blend_yaw(fix, before, marker, None)
    assert w3 == 1. and same is fix


def test_tracker_heading_std_grows_with_turning():
    t = m.PoseTracker(dict(forward=.1, backward=.1, left=90., right=90.))
    t.fix(26, dict(x=0., y=0., yaw=0., range_m=1.), 0.)
    t.imu_time = 0.
    assert abs(t.yaw_std(.1) - (m.YAW_FIX_STD_DEG + m.YAW_FIX_STD_PER_M)) < 1e-9
    t.imu_turn = math.radians(90.)
    assert t.yaw_std(.1) > t.yaw_fix_std + 2.
    assert t.yaw_std(5.) is None                     # IMU stale
