import math

from gc_arm_monitor.model import (CRIT, format_table, HealthModel, OK, STALE, Thresholds, WARN)

IFACES = ['position', 'velocity', 'effort', 'current', 'temperature']


def make(values):
    return (IFACES, values)


def test_ok_and_rate():
    m = HealthModel()
    for k in range(11):
        m.update(['joint5'], [make([0.5, 0.1, 0.0, 0.3, 35.0])], now=k * 0.01)
    rows = m.rows(now=0.105)
    assert rows[0]['level'] == OK
    assert abs(rows[0]['position_deg'] - math.degrees(0.5)) < 1e-9
    assert abs(rows[0]['rate_hz'] - 100.0) < 1.0


def test_temperature_and_current_levels():
    m = HealthModel(Thresholds(temp_warn=65, temp_crit=75, current_warn=5, current_crit=10))
    m.update(['a', 'b', 'c'], [make([0, 0, 0, 1.0, 70.0]), make([0, 0, 0, -11.0, 30.0]),
                               make([0, 0, 0, 0.0, 20.0])], now=1.0)
    levels = {r['name']: r['level'] for r in m.rows(now=1.0)}
    assert levels == {'a': WARN, 'b': CRIT, 'c': OK}
    assert m.worst_level(now=1.0) == CRIT


def test_stale_when_no_update():
    m = HealthModel(Thresholds(stale_s=0.5))
    m.update(['joint1'], [make([0, 0, 0, 0, 25.0])], now=0.0)
    assert m.rows(now=0.4)[0]['level'] == OK
    assert m.rows(now=0.6)[0]['level'] == STALE


def test_mock_joint_without_current_or_temperature():
    m = HealthModel()
    m.update(['joint1'], [(['position', 'velocity'], [0.0, 0.0])], now=0.0)
    row = m.rows(now=0.0)[0]
    assert row['level'] == OK and row['current'] is None
    text = format_table(m.rows(now=0.0), color=False)
    assert 'joint1' in text and 'OK' in text


def test_nan_values_are_ignored():
    m = HealthModel()
    m.update(['j'], [make([0, 0, 0, float('nan'), float('nan')])], now=0.0)
    assert m.rows(now=0.0)[0]['level'] == OK
