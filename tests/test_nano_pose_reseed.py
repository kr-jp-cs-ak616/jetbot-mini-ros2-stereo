import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('nano_pose_reseed', ROOT / 'scripts/nano_pose_reseed.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

NANO = {'x_m': .7, 'y_m': .3, 'yaw_deg': -170., 'std_m': .03, 'source': 'marker'}


def run(policy, start, end, valid, is_moving=False, nano=NANO, age=.2, step=.2):
    actions, t = [], start
    while t <= end + 1e-9:
        a = policy.update(t, valid, is_moving, nano, age)
        if a is not None:
            actions.append((round(t, 1), a))
        t += step
    return actions


def test_lost_tracking_is_reset_only_after_stopping():
    p = m.ReseedPolicy()
    assert run(p, 0., 5., valid=False, is_moving=True) == []
    actions = run(p, 5.2, 8., valid=False)
    assert actions and actions[0][1] == 'reset'
    assert actions[0][0] >= 6.2     # stopped >= 1 s


def test_reset_is_not_repeated_faster_than_retry():
    p = m.ReseedPolicy(retry_s=5.)
    resets = [t for t, a in run(p, 0., 9., valid=False) if a == 'reset']
    assert len(resets) == 2 and resets[1] - resets[0] >= 5.


def test_nano_pose_is_sent_once_after_tracking_returns():
    p = m.ReseedPolicy()
    run(p, 0., 3., valid=False)
    seeds = [a for _, a in run(p, 3.2, 6., valid=True) if a != 'reset']
    assert seeds == [('seed', NANO)]


def test_uncertain_or_old_nano_pose_is_not_sent():
    for nano, age in ((dict(NANO, std_m=.2), .2), (NANO, 3.), (None, None)):
        p = m.ReseedPolicy()
        run(p, 0., 3., valid=False)
        assert run(p, 3.2, 6., valid=True, nano=nano, age=age) == []


def test_valid_tracking_never_triggers_anything():
    assert run(m.ReseedPolicy(), 0., 10., valid=True) == []


def test_odom_validity_matches_the_boundary_node():
    assert m.odom_valid([.01] + [0] * 35, (0, 0, 0, 1))
    assert not m.odom_valid([9999.] + [0] * 35, (0, 0, 0, 1))
    assert not m.odom_valid([.01] + [0] * 35, (0, 0, 0, 0))
    assert m.moving([0, 60]) and not m.moving([0, 0]) and not m.moving(None)
