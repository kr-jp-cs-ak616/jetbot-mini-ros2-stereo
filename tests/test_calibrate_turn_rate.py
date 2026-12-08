import importlib.util, json, math
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location('ctr', Path(__file__).parents[1] / 'scripts/calibrate_turn_rate.py')
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)


def log(path, true_rate, turn_s, motion='left', start_yaw=-80., t0=1_000_000.):
    stamp = lambda t: __import__('datetime').datetime.fromtimestamp(t).strftime('%Y-%m-%dT%H:%M:%S.%fZ')
    lines = [dict(event='start'), dict(event='marker_fix', marker_id=24, yaw_deg=start_yaw)]
    times = [t0, t0]
    n = int(round(turn_s / .2))
    for i in range(n + 2):
        lines.append(dict(event='pose', motion=motion if i < n else 'stop')); times.append(t0 + .2 * i)
    sign = 1 if motion == 'left' else -1
    end = m.wrap_deg(start_yaw + sign * true_rate * turn_s)
    lines.append(dict(event='marker_fix', marker_id=24, yaw_deg=end)); times.append(t0 + .2 * (n + 1) + .1)
    path.write_text('\n'.join(json.dumps(dict(l, time_utc=stamp(t))) for l, t in zip(lines, times)))
    return path


def test_full_left_turn_rate_is_recovered(tmp_path):
    rows = m.analyse(m.read_events([log(tmp_path / 'a.jsonl', 88., 4.2)]), 90., 90.)
    assert len(rows) == 1 and rows[0]['left_s'] == pytest.approx(4.2, abs=.01)
    left, right = m.fit(rows, 90., 90.)
    assert left == pytest.approx(88., abs=.1) and right == 90.


def test_left_and_right_fitted_together(tmp_path):
    events = m.read_events([log(tmp_path / 'a.jsonl', 80., 4.6), log(tmp_path / 'b.jsonl', 95., 3.8, 'right', t0=1_000_100.)])
    left, right = m.fit(m.analyse(events, 90., 90.), 90., 90.)
    assert left == pytest.approx(80., abs=.1) and right == pytest.approx(95., abs=.1)


def test_true_delta_picks_whole_turns_near_prediction():
    assert m.true_delta(-7., 353.) == pytest.approx(353.)
    assert m.true_delta(10., -340.) == pytest.approx(-350.)


def test_driving_between_fixes_is_skipped(tmp_path):
    p = log(tmp_path / 'a.jsonl', 88., 4., motion='forward')
    assert m.analyse(m.read_events([p]), 90., 90.) == []
