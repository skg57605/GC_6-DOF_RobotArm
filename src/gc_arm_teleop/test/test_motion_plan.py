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
