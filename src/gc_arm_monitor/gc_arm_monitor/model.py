"""관절 상태 판정·표시 로직 (ROS 비의존 → 단위 테스트 가능).

입력은 joint_state_broadcaster의 /dynamic_joint_states 형식:
관절 이름 목록 + 관절마다 (인터페이스 이름 목록, 값 목록).
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

OK, WARN, CRIT, STALE = 0, 1, 2, 3
LEVEL_NAMES = {OK: 'OK', WARN: 'WARN', CRIT: 'CRIT', STALE: 'STALE'}


@dataclass
class Thresholds:
    temp_warn: float = 65.0     # [°C] 드라이버 정지(80 °C) 전 경고
    temp_crit: float = 75.0
    current_warn: float = 5.0   # [A] |전류|
    current_crit: float = 10.0
    stale_s: float = 0.5        # [s] 이 시간 동안 갱신 없으면 STALE


@dataclass
class JointRecord:
    values: Dict[str, float] = field(default_factory=dict)
    stamp: Optional[float] = None
    period_avg: Optional[float] = None  # 갱신 간격 이동평균 [s]


class HealthModel:
    def __init__(self, thresholds: Optional[Thresholds] = None):
        self.th = thresholds or Thresholds()
        self.joints: Dict[str, JointRecord] = {}

    def update(self, joint_names: Sequence[str],
               interfaces: Sequence[Tuple[Sequence[str], Sequence[float]]], now: float) -> None:
        for name, (if_names, if_values) in zip(joint_names, interfaces):
            rec = self.joints.setdefault(name, JointRecord())
            if rec.stamp is not None:
                dt = now - rec.stamp
                if dt > 0:
                    rec.period_avg = dt if rec.period_avg is None else 0.9 * rec.period_avg + 0.1 * dt
            rec.stamp = now
            rec.values.update({n: float(v) for n, v in zip(if_names, if_values)})

    def evaluate(self, name: str, now: float) -> Tuple[int, List[str]]:
        rec = self.joints[name]
        reasons: List[str] = []
        level = OK
        if rec.stamp is None or now - rec.stamp > self.th.stale_s:
            return STALE, ['갱신 없음']
        temp = rec.values.get('temperature')
        if temp is not None and not math.isnan(temp):
            if temp >= self.th.temp_crit:
                level = max(level, CRIT)
                reasons.append(f'온도 {temp:.0f}°C')
            elif temp >= self.th.temp_warn:
                level = max(level, WARN)
                reasons.append(f'온도 {temp:.0f}°C')
        cur = rec.values.get('current')
        if cur is not None and not math.isnan(cur):
            if abs(cur) >= self.th.current_crit:
                level = max(level, CRIT)
                reasons.append(f'전류 {cur:.1f}A')
            elif abs(cur) >= self.th.current_warn:
                level = max(level, WARN)
                reasons.append(f'전류 {cur:.1f}A')
        return level, reasons

    def rows(self, now: float) -> List[dict]:
        out = []
        for name in sorted(self.joints):
            rec = self.joints[name]
            level, reasons = self.evaluate(name, now)
            v = rec.values
            out.append({
                'name': name,
                'position_deg': math.degrees(v['position']) if 'position' in v else None,
                'velocity_deg_s': math.degrees(v['velocity']) if 'velocity' in v else None,
                'effort': v.get('effort'),
                'current': v.get('current'),
                'temperature': v.get('temperature'),
                'rate_hz': (1.0 / rec.period_avg) if rec.period_avg else None,
                'age_ms': (now - rec.stamp) * 1000.0 if rec.stamp is not None else None,
                'level': level,
                'reasons': reasons,
            })
        return out

    def worst_level(self, now: float) -> int:
        levels = [r['level'] for r in self.rows(now)]
        return max(levels) if levels else STALE


_COLORS = {OK: '\033[32m', WARN: '\033[33m', CRIT: '\033[31m', STALE: '\033[35m'}
_RESET = '\033[0m'


def _fmt(value: Optional[float], width: int, prec: int) -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return '-'.rjust(width)
    return f'{value:{width}.{prec}f}'


def format_table(rows: List[dict], color: bool = True) -> str:
    header = (f"{'관절':<8}{'상태':<7}{'위치°':>9}{'속도°/s':>9}{'전류A':>8}"
              f"{'온도°C':>8}{'갱신Hz':>8}{'경과ms':>8}  비고")
    lines = [header, '-' * 78]
    for r in rows:
        lvl = LEVEL_NAMES[r['level']]
        state = f"{_COLORS[r['level']]}{lvl:<7}{_RESET}" if color else f'{lvl:<7}'
        lines.append(
            f"{r['name']:<8}{state}"
            f"{_fmt(r['position_deg'], 9, 2)}{_fmt(r['velocity_deg_s'], 9, 1)}"
            f"{_fmt(r['current'], 8, 2)}{_fmt(r['temperature'], 8, 0)}"
            f"{_fmt(r['rate_hz'], 8, 0)}{_fmt(r['age_ms'], 8, 0)}  {', '.join(r['reasons'])}")
    return '\n'.join(lines)
