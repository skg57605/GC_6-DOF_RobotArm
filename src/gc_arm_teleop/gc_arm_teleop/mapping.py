"""조그 입력 → Servo 명령 변환 (ROS 비의존 → 단위 테스트 가능).

Servo 입력은 unitless([-1, 1]); 실제 속도는 servo.yaml의 scale이 곱해진다.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
FRAMES = ['base_link', 'tool0']

# 직교 조그 키: 키 → (축 인덱스 0~5 = x y z roll pitch yaw, 부호)
CARTESIAN_KEYS: Dict[str, Tuple[int, float]] = {
    'w': (0, +1.0), 's': (0, -1.0),
    'a': (1, +1.0), 'd': (1, -1.0),
    'q': (2, +1.0), 'e': (2, -1.0),
    'u': (3, +1.0), 'o': (3, -1.0),
    'i': (4, +1.0), 'k': (4, -1.0),
    'j': (5, +1.0), 'l': (5, -1.0),
}

HELP = """\
GC 6축 로봇팔 키보드 조그  (MoveIt Servo)
----------------------------------------------------------------
 모드 전환: m  (직교 ↔ 관절)      정지: 스페이스      종료: Ctrl+C
 속도 배율: [ 감소  ] 증가        직교 기준 좌표: t (base_link ↔ tool0)

 [직교 모드]  이동  w/s: ±X   a/d: ±Y   q/e: ±Z
              회전  u/o: ±Roll  i/k: ±Pitch  j/l: ±Yaw
 [관절 모드]  1~6: 관절 선택   w/s: 선택 관절 +/-
----------------------------------------------------------------
키를 누르고 있는 동안 움직이고, 떼면 약 0.15 s 뒤 정지합니다.
"""


@dataclass
class JogState:
    mode: str = 'cartesian'   # 'cartesian' | 'joint'
    frame_index: int = 0
    joint_index: int = 0
    speed: float = 0.5        # unitless 배율 0.1~1.0

    @property
    def frame(self) -> str:
        return FRAMES[self.frame_index]


@dataclass
class JogCommand:
    kind: str                                    # 'twist' | 'joint' | 'stop' | 'none'
    twist: List[float] = field(default_factory=lambda: [0.0] * 6)
    joint_name: Optional[str] = None
    joint_velocity: float = 0.0
    frame: str = 'base_link'
    message: Optional[str] = None                # 상태 변경 안내
    mode_changed: bool = False


def handle_key(state: JogState, key: str) -> JogCommand:
    """키 하나를 처리해 상태를 갱신하고 보낼 명령을 돌려준다."""
    if key == 'm':
        state.mode = 'joint' if state.mode == 'cartesian' else 'cartesian'
        return JogCommand('stop', message=f'모드: {"관절" if state.mode == "joint" else "직교"}',
                          mode_changed=True)
    if key == 't':
        state.frame_index = 1 - state.frame_index
        return JogCommand('stop', message=f'직교 기준 좌표: {state.frame}', frame=state.frame)
    if key == '[':
        state.speed = max(0.1, round(state.speed - 0.1, 2))
        return JogCommand('none', message=f'속도 배율 {state.speed:.1f}')
    if key == ']':
        state.speed = min(1.0, round(state.speed + 0.1, 2))
        return JogCommand('none', message=f'속도 배율 {state.speed:.1f}')
    if key == ' ':
        return JogCommand('stop', message='정지')

    if state.mode == 'joint':
        if key in '123456' and len(key) == 1:
            state.joint_index = int(key) - 1
            return JogCommand('stop', message=f'선택 관절: {JOINT_NAMES[state.joint_index]}')
        if key in ('w', 's'):
            sign = 1.0 if key == 'w' else -1.0
            return JogCommand('joint', joint_name=JOINT_NAMES[state.joint_index],
                              joint_velocity=sign * state.speed)
        return JogCommand('none')

    if key in CARTESIAN_KEYS:
        axis, sign = CARTESIAN_KEYS[key]
        twist = [0.0] * 6
        twist[axis] = sign * state.speed
        return JogCommand('twist', twist=twist, frame=state.frame)
    return JogCommand('none')


@dataclass
class JoyMapping:
    """게임패드 축/버튼 번호 (Xbox 계열 기본값, joy_node 기준). 패드마다 다르면 파라미터로 변경."""
    deadman_button: int = 4          # LB: 누르고 있어야만 동작
    mode_button: int = 7             # START: 직교/관절 전환
    axis_linear_x: int = 1           # 왼쪽 스틱 상하
    axis_linear_y: int = 0           # 왼쪽 스틱 좌우
    axis_linear_z_up: int = 5        # RT
    axis_linear_z_down: int = 2      # LT
    axis_angular_pitch: int = 4      # 오른쪽 스틱 상하
    axis_angular_yaw: int = 3        # 오른쪽 스틱 좌우
    deadzone: float = 0.1


def _dz(v: float, dz: float) -> float:
    return 0.0 if abs(v) < dz else v


def _trigger(v: float) -> float:
    """트리거: 놓으면 +1, 끝까지 당기면 -1 → 0~1로 변환."""
    return max(0.0, min(1.0, (1.0 - v) / 2.0))


def joy_to_twist(axes: Sequence[float], buttons: Sequence[int], m: JoyMapping,
                 speed: float = 1.0) -> Optional[List[float]]:
    """데드맨 버튼을 누른 상태에서만 twist를 돌려준다. 아니면 None(정지)."""
    def ax(i):
        return axes[i] if 0 <= i < len(axes) else 0.0

    if m.deadman_button >= len(buttons) or not buttons[m.deadman_button]:
        return None
    z = _trigger(ax(m.axis_linear_z_up)) - _trigger(ax(m.axis_linear_z_down))
    return [
        speed * _dz(ax(m.axis_linear_x), m.deadzone),
        speed * _dz(ax(m.axis_linear_y), m.deadzone),
        speed * _dz(z, m.deadzone),
        0.0,
        speed * _dz(ax(m.axis_angular_pitch), m.deadzone),
        speed * _dz(ax(m.axis_angular_yaw), m.deadzone),
    ]
