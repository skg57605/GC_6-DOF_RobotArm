import math

from gc_arm_teleop import motion_plan as mp


def _norm(v):
    return math.sqrt(sum(x * x for x in v))


# 툴 아래 방향 시작 자세 (ready 근처): 툴 z = -z, 툴 x = +x
R_DOWN = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
START = ((0.30, 0.0, 0.30), R_DOWN)


def test_quat_roundtrip():
    R = mp._matmul(mp.axis_angle((0.0, 0.6, 0.8), 0.7), R_DOWN)
    R2 = mp.quat_to_mat(mp.mat_to_quat(R))
    assert all(abs(R[i][j] - R2[i][j]) < 1e-9 for i in range(3) for j in range(3))


def test_pivot_keeps_tip_fixed_and_tilts_by_cone():
    tip = 0.1
    P = mp.pivot_point(START, tip)
    assert _norm(mp._sub(P, (0.30, 0.0, 0.20))) < 1e-12  # 툴 z = 아래 → 고정점은 10 cm 아래
    for seg in mp.pivot_segments(START, tip, 15.0, 1.0):
        for p, R in seg:
            z = mp._col(R, 2)
            tip_pos = mp._add(p, mp._mul(z, tip))
            assert _norm(mp._sub(tip_pos, P)) < 1e-9
            assert math.degrees(math.acos(max(-1.0, min(1.0, -z[2])))) <= 15.0 + 1e-9
    around = mp.pivot_segments(START, tip, 15.0, 1.0)[1]
    for p, R in around:
        z = mp._col(R, 2)
        assert abs(math.degrees(math.acos(-z[2])) - 15.0) < 1e-9
    # 한 바퀴 끝 = 시작 기울기 방향, 되돌리기 끝 = 시작 자세
    back_end = mp.pivot_segments(START, tip, 15.0, 1.0)[2][-1]
    assert _norm(mp._sub(back_end[0], START[0])) < 1e-9


def test_circle_radius_and_fixed_orientation():
    segs = mp.circle_segments(START, 0.05, 1.0)
    for p, R in segs[1]:
        assert abs(_norm(mp._sub(p, START[0])) - 0.05) < 1e-12
        assert abs(p[2] - 0.30) < 1e-12  # 수평
        assert R == R_DOWN
    assert _norm(mp._sub(segs[2][-1][0], START[0])) < 1e-12


def test_retime_respects_velocity_and_ends_at_rest():
    pos = [[0.01 * i, 0.0] for i in range(101)]  # 1 rad
    vmax = [1.0, 1.0]
    times, vels = mp.retime(pos, vmax, 0.5, ramp_s=0.5)
    assert times[0] == 0.0 and all(b > a for a, b in zip(times, times[1:]))
    assert mp.peak_joint_velocity(pos, times) <= 0.5 + 1e-9
    assert vels[0] == [0.0, 0.0] and vels[-1] == [0.0, 0.0]
    assert times[-1] > 1.0 / 0.5  # 가감속 포함 → 전속 시간보다 김


def test_retime_handles_duplicate_points():
    times, _ = mp.retime([[0.0], [0.0], [0.1]], [1.0], 1.0)
    assert all(b > a for a, b in zip(times, times[1:]))


def test_rpy_roundtrip_and_down():
    for rpy in [(0.1, -0.4, 2.0), (math.pi, 0.0, 0.0), (0.3, 1.2, -2.5)]:
        r2 = mp.mat_to_rpy(mp.rpy_to_mat(*rpy))
        R1, R2 = mp.rpy_to_mat(*rpy), mp.rpy_to_mat(*r2)
        assert mp.rotation_angle(R1, R2) < 1e-6  # acos 정밀도 한계
    # 툴 아래 = roll 180°
    assert mp.rotation_angle(mp.down_mat(0.0), mp.rpy_to_mat(math.pi, 0.0, 0.0)) < 1e-9
    assert mp.down_mat(0.0) == [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    D = mp.down_mat(math.radians(30))
    assert abs(mp._col(D, 0)[1] - 0.5) < 1e-12 and mp._col(D, 2) == (0.0, 0.0, -1.0)


def test_format_pose():
    s = mp.format_pose(((0.3, 0.0, 0.2), mp.down_mat(0.0)))
    assert 'x    300.0' in s and 'roll   180.0' in s


def test_resolve_target():
    cur = ((0.3, 0.0, 0.2), mp.down_mat(0.0))
    # 절대, 자세 유지
    p, R = mp.resolve_target(cur, (0.25, 0.1, 0.3))
    assert p == (0.25, 0.1, 0.3) and R == cur[1]
    # 상대 (base)
    p, _ = mp.resolve_target(cur, (0.0, 0.0, -0.05), rel=True)
    assert abs(p[2] - 0.15) < 1e-12
    # 상대 (툴 축): 툴 z = 아래 → 툴 +z 3 cm = 높이 -3 cm
    p, _ = mp.resolve_target(cur, (0.0, 0.0, 0.03), rel=True, tool=True)
    assert abs(p[2] - 0.17) < 1e-12 and abs(p[0] - 0.3) < 1e-12
    # 자세 지정
    _, R = mp.resolve_target(cur, (0.3, 0, 0.2), rpy_deg=(0.0, 0.0, 0.0))
    assert mp.rotation_angle(R, [[1, 0, 0], [0, 1, 0], [0, 0, 1]]) < 1e-9
    _, R = mp.resolve_target(cur, (0.3, 0, 0.2), down_yaw_deg=90.0)
    assert abs(mp._col(R, 0)[1] - 1.0) < 1e-12
