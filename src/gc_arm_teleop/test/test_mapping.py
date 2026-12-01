from gc_arm_teleop.mapping import handle_key, joy_to_twist, JogState, JoyMapping


def test_cartesian_keys_scale_with_speed():
    s = JogState(speed=0.5)
    c = handle_key(s, 'w')
    assert c.kind == 'twist' and c.twist == [0.5, 0, 0, 0, 0, 0] and c.frame == 'base_link'
    c = handle_key(s, 'l')
    assert c.twist[5] == -0.5


def test_mode_frame_speed_and_stop():
    s = JogState()
    assert handle_key(s, 't').frame == 'tool0'
    assert handle_key(s, 'w').frame == 'tool0'
    for _ in range(20):
        handle_key(s, ']')
    assert s.speed == 1.0
    for _ in range(20):
        handle_key(s, '[')
    assert s.speed == 0.1
    assert handle_key(s, ' ').kind == 'stop'
    c = handle_key(s, 'm')
    assert c.mode_changed and s.mode == 'joint'


def test_joint_mode_select_and_jog():
    s = JogState(mode='joint', speed=0.3)
    assert handle_key(s, '4').message.endswith('joint4')
    c = handle_key(s, 's')
    assert c.kind == 'joint' and c.joint_name == 'joint4' and c.joint_velocity == -0.3
    assert handle_key(s, 'q').kind == 'none'  # 관절 모드에서 직교 키는 무시


def test_joy_requires_deadman():
    m = JoyMapping()
    axes = [0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0, 0]
    buttons = [0] * 8
    assert joy_to_twist(axes, buttons, m) is None
    buttons[m.deadman_button] = 1
    t = joy_to_twist(axes, buttons, m, speed=0.5)
    assert t[0] == 0.5          # 왼쪽 스틱 위
    assert t[2] == 0.0          # 트리거 둘 다 놓음


def test_joy_deadzone_and_triggers():
    m = JoyMapping(deadzone=0.2)
    axes = [0.1, 0.0, -1.0, 0.0, 0.0, 1.0, 0, 0]  # LT 끝까지 = 아래로
    buttons = [0] * 8
    buttons[m.deadman_button] = 1
    t = joy_to_twist(axes, buttons, m)
    assert t[1] == 0.0 and t[2] == -1.0


def test_wiggle_plan_relative_and_selected_only():
    import math
    from gc_arm_teleop.wiggle_plan import peak_velocity_deg_s, plan_wiggle
    q0 = [0.1, 1.5, -1.5, 0.0, -1.0, 0.3]
    active = [False, False, False, False, True, False]
    pts = plan_wiggle(q0, active, amp_deg=5.0, leg_s=2.0, cycles=1)
    assert [t for t, _ in pts] == [2.0, 4.0, 6.0, 8.0]
    amp = math.radians(5.0)
    assert abs(pts[0][1][4] - (-1.0 + amp)) < 1e-12
    assert abs(pts[2][1][4] - (-1.0 - amp)) < 1e-12
    assert pts[3][1] == q0                     # 마지막은 시작 위치로 복귀
    assert all(p[1][1] == 1.5 for p in pts)    # 선택 안 한 관절은 고정
    assert peak_velocity_deg_s(5.0, 2.0) == 3.75


def test_wiggle_plan_rejects_bad_args():
    import pytest
    from gc_arm_teleop.wiggle_plan import plan_wiggle
    with pytest.raises(ValueError):
        plan_wiggle([0.0], [True], amp_deg=0.0, leg_s=1.0)
