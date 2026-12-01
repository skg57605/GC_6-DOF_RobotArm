"""현재 위치 기준 상대 왕복(±진폭) 궤적 생성 (ROS 비의존 → 단위 테스트 가능).

영점을 아직 맞추지 않은 상태에서도 안전하게 여러 관절을 동시에 움직여 보기 위한 시험용.
경유점: 현재 → +진폭 → 현재 → -진폭 → 현재 (cycles 회), 경유점마다 속도 0 (부드러운 3차 보간)
"""

import math
from typing import List, Sequence, Tuple


def plan_wiggle(q0: Sequence[float], active: Sequence[bool], amp_deg: float, leg_s: float,
                cycles: int = 1) -> List[Tuple[float, List[float]]]:
    """(time_from_start [s], positions [rad]) 목록을 돌려준다."""
    if amp_deg <= 0 or leg_s <= 0 or cycles < 1:
        raise ValueError('amp_deg, leg_s > 0, cycles >= 1')
    if len(q0) != len(active):
        raise ValueError('q0와 active 길이가 다름')
    amp = math.radians(amp_deg)
    pattern = [+1.0, 0.0, -1.0, 0.0] * cycles
    points = []
    t = 0.0
    for k in pattern:
        t += leg_s
        points.append((t, [q + (k * amp if a else 0.0) for q, a in zip(q0, active)]))
    return points


def peak_velocity_deg_s(amp_deg: float, leg_s: float) -> float:
    """경유점 속도 0인 3차 보간 구간의 최대 속도 = 1.5 × 진폭 / 구간 시간."""
    return 1.5 * amp_deg / leg_s
