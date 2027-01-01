"""관절 상태 판정·표시 로직 (ROS 비의존 → 단위 테스트 가능).

입력은 joint_state_broadcaster의 /dynamic_joint_states 형식:
관절 이름 목록 + 관절마다 (인터페이스 이름 목록, 값 목록).
"""

from dataclasses import dataclass, field
import math
import unicodedata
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


# RViz 표시용 색 (r, g, b, a)
LEVEL_RGBA = {OK: (0.3, 0.95, 0.4, 1.0), WARN: (1.0, 0.8, 0.1, 1.0),
              CRIT: (1.0, 0.25, 0.2, 1.0), STALE: (0.8, 0.4, 0.9, 1.0)}


# RViz 텍스트 마커: 공백과 ASCII 밖 문자(°, 한글 등)에서 글자 간격이 크게 벌어지거나 글자가 사라짐(실기 확인)
# → RViz용 문자열은 공백 없는 ASCII로만 만든다 (구분자 '=' ',').
_ASCII_REASON = {'온도': 'temp', '전류': 'cur', '갱신 없음': 'stale'}


def _ascii(text: str) -> str:
    for k, v in _ASCII_REASON.items():
        text = text.replace(k, v)
    return text.replace('°C', 'C').encode('ascii', 'replace').decode().replace('?', '')


def joint_label(row: dict) -> str:
    """RViz 관절 옆 라벨 (공백 없는 ASCII): 'J2=90.0deg,41C,1.23A'  (없는 값은 생략)"""
    name = row['name']
    head = 'J' + name[len('joint'):] if name.startswith('joint') else name
    parts = []
    if row.get('position_deg') is not None:
        parts.append(f"{row['position_deg']:.1f}deg")
    temp, cur = row.get('temperature'), row.get('current')
    if temp is not None and not math.isnan(temp):
        parts.append(f'{temp:.0f}C')
    if cur is not None and not math.isnan(cur):
        parts.append(f'{cur:.2f}A')
    if row.get('level') == STALE:
        parts.append('STALE')
    elif row.get('reasons'):
        parts.append('!' + _ascii('/'.join(row['reasons'])).replace(' ', ''))
    return head + '=' + ','.join(parts)


def summary_lines(rows: List[dict]) -> List[str]:
    """요약 패널 줄 (공백 없는 ASCII): 'J2=90.0deg,38C,1.20A,OK'"""
    out = ['joint=deg,C,A,state']
    for r in rows:
        def f(v, prec):
            return '-' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.{prec}f}'
        name = 'J' + r['name'][len('joint'):] if r['name'].startswith('joint') else r['name']
        out.append(f"{name}={f(r.get('position_deg'), 1)}deg,{f(r.get('temperature'), 0)}C,"
                   f"{f(r.get('current'), 2)}A,{LEVEL_NAMES[r['level']]}")
    return out


_COLORS = {OK: '\033[32m', WARN: '\033[33m', CRIT: '\033[31m', STALE: '\033[35m'}
_RESET = '\033[0m'


def display_width(text: str) -> int:
    """터미널 표시 폭: 한글 등 전각 문자는 2칸."""
    return sum(2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1 for ch in text)


def _pad(text: str, width: int, right: bool = True) -> str:
    gap = max(0, width - display_width(text))
    return ' ' * gap + text if right else text + ' ' * gap


def _num(value: Optional[float], prec: int) -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return '-'
    return f'{value:.{prec}f}'


# (머리글, 폭, 오른쪽 정렬)
_COLUMNS = [('관절', 8, False), ('상태', 7, False), ('위치°', 9, True), ('속도°/s', 10, True),
            ('전류A', 8, True), ('온도°C', 8, True), ('갱신Hz', 8, True), ('경과ms', 8, True)]


def format_table(rows: List[dict], color: bool = True) -> str:
    header = ''.join(_pad(h, w, r) for h, w, r in _COLUMNS) + '  비고'
    lines = [header, '-' * display_width(header)]
    for r in rows:
        lvl = LEVEL_NAMES[r['level']]
        state = _pad(lvl, _COLUMNS[1][1], False)
        if color:
            state = f"{_COLORS[r['level']]}{state}{_RESET}"
        cells = [
            _pad(r['name'], _COLUMNS[0][1], False),
            state,
            _pad(_num(r['position_deg'], 2), _COLUMNS[2][1]),
            _pad(_num(r['velocity_deg_s'], 1), _COLUMNS[3][1]),
            _pad(_num(r['current'], 2), _COLUMNS[4][1]),
            _pad(_num(r['temperature'], 0), _COLUMNS[5][1]),
            _pad(_num(r['rate_hz'], 0), _COLUMNS[6][1]),
            _pad(_num(r['age_ms'], 0), _COLUMNS[7][1]),
        ]
        lines.append(''.join(cells) + '  ' + ', '.join(r['reasons']))
    return '\n'.join(lines)
