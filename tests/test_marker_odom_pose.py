import importlib.util
import math
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    'marker_odom_pose', Path(__file__).resolve().parents[1] / 'scripts/marker_odom_pose.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def close(a, b):
    assert a[0] == pytest.approx(b[0], abs=1e-9) and a[1] == pytest.approx(b[1], abs=1e-9)
    assert m.wrap(a[2] - b[2]) == pytest.approx(0., abs=1e-9)


def test_compose_and_inverse():
    a = (1., 2., math.radians(30))
    close(m.compose(a, m.inverse(a)), (0., 0., 0.))
    close(m.compose((0., 0., math.pi / 2), (1., 0., 0.)), (0., 1., math.pi / 2))


def test_odometry_motion_is_carried_from_the_marker_fix():
    t = m.Tracker()
    # Odometry frame is arbitrary: robot at odom (5, 5) facing +y when the marker fix arrives.
    t.on_odom(0., (5., 5., math.pi / 2), .01)
    assert t.on_anchor(0., (-0.76, 0.80, -math.pi / 2), .05)
    # Robot drives 0.10 m forward in steps, then turns left 90°.
    for i in range(1, 11):
        result = t.on_odom(i * .1, (5., 5. + .01 * i, math.pi / 2), .01)
    pose, std = result
    close(pose, (-0.76, 0.70, -math.pi / 2))
    result = t.on_odom(1.1, (5., 5.1, math.pi), .01)
    close(result[0], (-0.76, 0.70, 0.))
    assert std == pytest.approx(math.hypot(.05, .01), abs=1e-6)


def test_lost_odometry_holds_until_next_fix():
    t = m.Tracker()
    t.on_odom(0., (0., 0., 0.), .01)
    t.on_anchor(0., (1., 1., 0.), .05)
    assert t.on_odom(.1, (0., 0., 0.), 9999.) is None and not t.valid
    # A reset odometry frame must not be applied to the old anchor.
    assert t.on_odom(.2, (3., 3., 0.), .01) is not None
    assert t.on_odom(.3, (3.5, 3., 0.), .01) is None and not t.valid


def test_anchor_requires_odometry():
    t = m.Tracker()
    assert not t.on_anchor(0., (0., 0., 0.), .05)
