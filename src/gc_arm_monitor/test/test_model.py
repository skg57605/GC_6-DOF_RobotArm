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


def test_columns_line_up_with_korean_headers():
    from gc_arm_monitor.model import display_width
    m = HealthModel()
    for k in range(5):
        m.update(['joint1', 'joint2'], [make([0.1, 0.0, 0.0, float('nan'), float('nan')]),
                                        make([1.0, 0.2, 0.0, 1.25, 38.0])], now=k * 0.01)
    lines = format_table(m.rows(now=0.04), color=False).splitlines()
    header, row_mks, row_ak = lines[0], lines[2], lines[3]

    def col_end(line, token):
        # token이 끝나는 위치의 표시 폭
        i = line.index(token) + len(token)
        return display_width(line[:i])

    # 온도 열: 머리글 '온도°C'의 끝과 값의 끝이 같은 칸에 정렬
    assert col_end(header, '온도°C') == col_end(row_ak, '38')
    # 갱신 열도 정렬 (100 Hz가 온도 열 밑에 오지 않음)
    assert col_end(header, '갱신Hz') == col_end(row_ak, '100')
    # MKS(전류·온도 없음)는 '-'로 표시
    assert row_mks.split()[4:6] == ['-', '-']


def test_joint_label_and_summary():
    from gc_arm_monitor.model import joint_label, summary_lines
    m = HealthModel()
    m.update(['joint2', 'joint1'],
             [(['position', 'velocity', 'current', 'temperature'], [1.5708, 0.0, 1.234, 41.0]),
              (['position', 'velocity', 'current', 'temperature'], [0.0, 0.0, float('nan'), float('nan')])],
             now=10.0)
    rows = {r['name']: r for r in m.rows(10.1)}
    assert joint_label(rows['joint2']) == 'J2=90.0deg,41C,1.23A'
    assert joint_label(rows['joint1']) == 'J1=0.0deg'          # MKS: 온도·전류 없음
    lines = summary_lines(m.rows(10.1))
    assert lines[0].startswith('joint') and len(lines) == 3
    assert all(line.isascii() and ' ' not in line for line in lines)
    assert 'OK' in lines[1] and '-' in lines[1]               # joint1: 온도·전류 '-'
    stale = {r['name']: r for r in m.rows(20.0)}['joint2']
    assert joint_label(stale).endswith('STALE')
    hot = HealthModel()
    hot.update(['joint3'], [(['position', 'temperature'], [0.0, 70.0])], now=1.0)
    label = joint_label(hot.rows(1.0)[0])
    assert label.isascii() and ' ' not in label and 'temp' in label
