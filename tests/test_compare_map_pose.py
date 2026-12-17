import csv
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location(
    'compare_map_pose', Path(__file__).resolve().parents[1] / 'scripts/compare_map_pose.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def test_yaw_mean_wraps_across_180_degrees():
    poses = [(1., 2., math.radians(179.)), (1., 2., math.radians(-179.))]
    s = m.summarize(poses)
    assert abs(abs(s['yaw_deg']) - 180.) < 1e-6
    assert s['spread_yaw_deg'] == pytest.approx(1.)
    assert s['spread_xy_m'] == 0.


def test_quaternion_yaw():
    half = math.radians(30.)
    q = SimpleNamespace(x=0., y=0., z=math.sin(half), w=math.cos(half))
    assert math.degrees(m.yaw_from_quaternion(q)) == pytest.approx(60.)


def test_row_errors_and_csv_roundtrip(tmp_path):
    estimate = m.summarize([(0.53, 0.07, math.radians(-5.)), (0.57, 0.07, math.radians(-3.))])
    row = m.comparison_row('P1', 'tf', (0.50, 0.10, 355.), estimate)
    assert row['error_x_cm'] == '5.0' and row['error_y_cm'] == '-3.0'
    assert row['error_xy_cm'] == f'{math.hypot(5, 3):.1f}'
    assert row['true_yaw_deg'] == '-5.0' and row['error_yaw_deg'] == '1.0'
    path = tmp_path / 'out' / 'c.csv'
    m.append_row(path, row)
    m.append_row(path, m.comparison_row('P2', 'tf', (0., 0., None), m.summarize([(0.1, 0., 0.)])))
    rows = m.read_rows(path)
    assert [r['label'] for r in rows] == ['P1', 'P2'] and rows[1]['error_yaw_deg'] == ''
    assert next(csv.reader(path.open())) == list(m.FIELDS)
    s = m.error_summary(rows)
    assert s['count'] == 2 and s['max_cm'] == pytest.approx(10.)
    assert s['median_cm'] == pytest.approx((5.8 + 10.) / 2)


def test_empty_samples_rejected():
    with pytest.raises(ValueError):
        m.summarize([])
