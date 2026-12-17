import importlib.util
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('command_odometry', ROOT / 'scripts/command_odometry.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

RATES = dict(forward=.1, backward=.08, left=90., right=80.)


@pytest.mark.parametrize('pwm, state', [
    ([100, 100], 'forward'), ([-100, -100], 'backward'), ([-100, 100], 'left'),
    ([100, -100], 'right'), ([0, 0], 'stop'), ([100, 0], 'stop'), (None, 'stop'),
])
def test_motion_state_from_applied_pwm(pwm, state):
    assert m.motion_state(pwm) == state


def test_integration_of_turns_and_straight_moves():
    pose = (0., 0., 0.)
    for _ in range(10):                                   # 1 s left turn at 90 deg/s
        pose = m.integrate(pose, *m.velocity('left', RATES), .1)
    assert math.degrees(pose[2]) == pytest.approx(90.)
    assert pose[:2] == pytest.approx((0., 0.))
    pose = m.integrate(pose, *m.velocity('forward', RATES), 2.)   # 20 cm along +Y now
    assert pose[:2] == pytest.approx((0., .2), abs=1e-9)
    pose = m.integrate(pose, *m.velocity('right', RATES), 1.)
    assert math.degrees(pose[2]) == pytest.approx(10.)
    pose = m.integrate(pose, *m.velocity('backward', RATES), 1.)
    assert math.hypot(pose[0], pose[1] - .2) == pytest.approx(.08)


def test_arc_integration_matches_small_steps():
    exact = m.integrate((0., 0., 0.), .1, .5, 2.)
    small = (0., 0., 0.)
    for _ in range(2000):
        small = m.integrate(small, .1, 0., .001)
        small = m.integrate(small, 0., .5, .001)
    assert exact == pytest.approx(small, abs=1e-3)


def test_calibration_measures_rates_from_reference_motion():
    c = m.Calibration()
    c.add('left', 2., (0., 0., 0.), (0., 0., math.radians(120)))
    c.add('forward', 2., (0., 0., 0.), (.24, 0., 0.))
    c.add('right', .5, (0., 0., 0.), (0., 0., -.5))           # too short in total: not reported
    assert c.result() == {'left': 60., 'forward': .12}


def test_gate_removes_motion_the_motors_did_not_make():
    assert m.gate_delta('stop', (.3, .1, .2)) == (0., 0., 0.)
    dx, dy, dyaw = m.gate_delta('left', (.2, .05, .5))
    assert dyaw == .5 and math.hypot(dx, dy) == pytest.approx(.06 * .5 + .005)
    assert m.gate_delta('left', (0., 0., -.3))[2] == 0.          # wrong-way rotation dropped
    assert m.gate_delta('right', (0., 0., -.3))[2] == -.3
    assert m.gate_delta('forward', (.05, .02, .01)) == (.05, 0., .01)
    assert m.gate_delta('forward', (-.05, 0., 0.))[0] == 0.
    assert m.gate_delta('backward', (-.05, .03, 0.)) == (-.05, 0., 0.)


def test_relative_and_apply_are_inverse():
    a, b = (1., 2., .7), (1.3, 1.8, -.4)
    assert m.apply(a, m.relative(a, b)) == pytest.approx(b)
