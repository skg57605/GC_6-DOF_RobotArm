"""데모 동작 경로 생성·시간 배분 (ROS 비의존 → 단위 테스트 가능).

자세 표현: 위치 (x, y, z) [m] + 회전행렬 R (3×3, 열 = 툴 x/y/z 축, base_link 기준).

- pivot: 툴 끝점(플랜지에서 툴 z축으로 tip 만큼 앞)을 공간에 고정하고 툴 축을 원뿔 모양으로 돌림
  (로봇 정밀도 시연에 흔히 쓰는 '한 점 기준 회전'). 툴 롤은 최소 회전으로 유지.
- circle: 툴 자세를 고정하고 툴 위치로 원을 그림.

각 동작은 [나가기, 반복, 돌아오기] 세 구간으로 나뉘며, 구간 사이에서 잠깐 멈춤(속도 0).
"""

import math
from typing import List, Sequence, Tuple

Vec = Tuple[float, float, float]
Mat = List[List[float]]  # 행 우선 3×3
Pose = Tuple[Vec, Mat]


# ---------------------------------------------------------------- 벡터/행렬
def _add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def _sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def _mul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def _dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _col(R: Mat, j: int) -> Vec:
    return (R[0][j], R[1][j], R[2][j])


def _matmul(A: Mat, B: Mat) -> Mat:
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def axis_angle(k: Vec, a: float) -> Mat:
    """단위 축 k 둘레로 a [rad] 회전 (Rodrigues)"""
    x, y, z = k
    c, s, t = math.cos(a), math.sin(a), 1.0 - math.cos(a)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def quat_to_mat(q: Sequence[float]) -> Mat:
    """(x, y, z, w) → 회전행렬"""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def mat_to_quat(R: Mat) -> Tuple[float, float, float, float]:
    """회전행렬 → (x, y, z, w)"""
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s, 0.25 * s)
    if R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        return (0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s, (R[2][1] - R[1][2]) / s)
    if R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        return ((R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s, (R[0][2] - R[2][0]) / s)
    s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
    return ((R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s, (R[1][0] - R[0][1]) / s)


# ---------------------------------------------------------------- 경로
def pivot_point(start: Pose, tip: float) -> Vec:
    """고정할 점 = 플랜지 + tip × 툴 z축"""
    p0, R0 = start
    return _add(p0, _mul(_col(R0, 2), tip))


def pivot_pose(start: Pose, tip: float, alpha: float, theta: float) -> Pose:
    """툴 축을 시작 축에서 alpha만큼, 방위 theta(툴 x축 기준) 방향으로 기울인 자세. 끝점은 고정."""
    p0, R0 = start
    x0, y0 = _col(R0, 0), _col(R0, 1)
    # 기울임 축 k = z0 × (cosθ x0 + sinθ y0) = cosθ y0 - sinθ x0
    k = _sub(_mul(y0, math.cos(theta)), _mul(x0, math.sin(theta)))
    R = _matmul(axis_angle(k, alpha), R0)
    P = pivot_point(start, tip)
    return (_sub(P, _mul(_col(R, 2), tip)), R)


def pivot_segments(start: Pose, tip: float, cone_deg: float, loops: float,
                   step_deg: float = 2.0, ramp_steps: int = 20) -> List[List[Pose]]:
    """[기울이기, 원뿔 회전 loops바퀴, 되돌리기] 구간별 자세 목록 (각 구간 첫 점 = 이전 구간 끝점 제외)"""
    a = math.radians(cone_deg)
    out = [pivot_pose(start, tip, a * i / ramp_steps, 0.0) for i in range(1, ramp_steps + 1)]
    n = max(1, int(round(360.0 * loops / step_deg)))
    around = [pivot_pose(start, tip, a, 2 * math.pi * loops * i / n) for i in range(1, n + 1)]
    th_end = 2 * math.pi * loops
    back = [pivot_pose(start, tip, a * (1 - i / ramp_steps), th_end) for i in range(1, ramp_steps + 1)]
    return [out, around, back]


def circle_segments(start: Pose, radius: float, loops: float, plane: str = 'horizontal',
                    step_deg: float = 2.0, radial_step: float = 0.005) -> List[List[Pose]]:
    """툴 자세 고정, 시작 위치를 중심으로 반지름 radius 원. plane: horizontal(base xy) | tool(툴 xy 평면)"""
    p0, R0 = start
    if plane == 'tool':
        e1, e2 = _col(R0, 0), _col(R0, 1)
    else:
        e1, e2 = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
    m = max(1, int(math.ceil(radius / radial_step)))
    out = [(_add(p0, _mul(e1, radius * i / m)), R0) for i in range(1, m + 1)]
    n = max(1, int(round(360.0 * loops / step_deg)))
    around = []
    for i in range(1, n + 1):
        th = 2 * math.pi * loops * i / n
        around.append((_add(p0, _add(_mul(e1, radius * math.cos(th)), _mul(e2, radius * math.sin(th)))), R0))
    th_end = 2 * math.pi * loops
    end = _add(_mul(e1, radius * math.cos(th_end)), _mul(e2, radius * math.sin(th_end)))
    back = [(_add(p0, _mul(end, 1 - i / m)), R0) for i in range(1, m + 1)]
    return [out, around, back]


# ---------------------------------------------------------------- 시간 배분
def retime(positions: Sequence[Sequence[float]], vmax: Sequence[float], scale: float,
           ramp_s: float = 0.5) -> Tuple[List[float], List[List[float]]]:
    """관절 경로점에 시간 배분: 관절별 최대속도 × scale 이하, 시작·끝은 ramp_s에 걸쳐 가감속.

    반환: (각 점의 시각 [s], 각 점의 관절 속도). 첫 점 시각 0, 첫·끝 속도 0.
    """
    n = len(positions)
    if n == 0:
        return [], []
    # 전속 기준 구간 시간 = 가장 빡빡한 관절 기준
    nominal = [0.0]
    for i in range(1, n):
        d = max(abs(positions[i][j] - positions[i - 1][j]) / (vmax[j] * scale) for j in range(len(vmax)))
        nominal.append(d)
    total = sum(nominal)
    # 속도 비율 v(s) = min(1, √(s/ramp), √((S-s)/ramp)) (등가속 가감속과 같은 꼴), 최소 0.05
    times = [0.0]
    s = 0.0
    for i in range(1, n):
        mid = s + nominal[i] / 2
        v = min(1.0, math.sqrt(max(mid, 0.0) / ramp_s), math.sqrt(max(total - mid, 0.0) / ramp_s))
        times.append(times[-1] + max(nominal[i] / max(v, 0.05), 1e-3))  # 시각은 반드시 증가
        s += nominal[i]
    if times[-1] <= 0.0:  # 움직임 없음
        times = [0.01 * i for i in range(n)]
    vels = [[0.0] * len(vmax) for _ in range(n)]
    for i in range(1, n - 1):
        dt = times[i + 1] - times[i - 1]
        vels[i] = [(positions[i + 1][j] - positions[i - 1][j]) / dt for j in range(len(vmax))]
    return times, vels


def peak_joint_velocity(positions: Sequence[Sequence[float]], times: Sequence[float]) -> float:
    """구간 평균 속도의 최댓값 [rad/s] (검증용)"""
    peak = 0.0
    for i in range(1, len(positions)):
        dt = times[i] - times[i - 1]
        if dt > 0:
            peak = max(peak, max(abs(a - b) / dt for a, b in zip(positions[i], positions[i - 1])))
    return peak


# ---------------------------------------------------------------- 자세 지정 (move_to)
def rpy_to_mat(roll: float, pitch: float, yaw: float) -> Mat:
    """고정축 X→Y→Z 회전 (ROS RPY 관례) = Rz(yaw)·Ry(pitch)·Rx(roll) [rad]"""
    return _matmul(axis_angle((0.0, 0.0, 1.0), yaw),
                   _matmul(axis_angle((0.0, 1.0, 0.0), pitch), axis_angle((1.0, 0.0, 0.0), roll)))


def mat_to_rpy(R: Mat) -> Tuple[float, float, float]:
    """rpy_to_mat의 역 [rad]. pitch = ±90°(짐벌락)에서는 roll = 0으로 둠"""
    sp = -R[2][0]
    if abs(sp) >= 1.0 - 1e-9:
        pitch = math.copysign(math.pi / 2, sp)
        return (0.0, pitch, math.atan2(-R[0][1], R[1][1]))
    return (math.atan2(R[2][1], R[2][2]), math.asin(sp), math.atan2(R[1][0], R[0][0]))


def down_mat(yaw: float = 0.0) -> Mat:
    """툴 z축이 바닥(-Z)을 향하고 툴 x축이 수평 방향 yaw [rad]인 자세 (yaw 0 = 툴 x가 +X)"""
    c, s = math.cos(yaw), math.sin(yaw)
    # 열: x = (c, s, 0), y = z × x = (s, -c, 0), z = (0, 0, -1)
    return [[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]]


def rotation_angle(A: Mat, B: Mat) -> float:
    """두 자세 사이 회전각 [rad]"""
    tr = sum(A[k][i] * B[k][i] for i in range(3) for k in range(3))  # trace(Aᵀ·B)
    return math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0)))


def format_pose(p: Pose) -> str:
    (x, y, z), R = p
    r, pi, yw = (math.degrees(a) for a in mat_to_rpy(R))
    return (f'x {x * 1000:8.1f}  y {y * 1000:8.1f}  z {z * 1000:8.1f} mm   '
            f'roll {r:7.1f}  pitch {pi:7.1f}  yaw {yw:7.1f} deg')


def resolve_target(current: Pose, xyz: Vec, rel: bool = False, tool: bool = False,
                   down_yaw_deg=None, rpy_deg=None) -> Pose:
    """move_to 목표 자세. xyz [m]: 절대 좌표, 또는 rel이면 이동량(tool이면 툴 축 기준).
    자세: down_yaw_deg(툴 아래) > rpy_deg > 현재 유지"""
    p0, R0 = current
    if rel:
        if tool:
            d = _add(_add(_mul(_col(R0, 0), xyz[0]), _mul(_col(R0, 1), xyz[1])), _mul(_col(R0, 2), xyz[2]))
        else:
            d = tuple(xyz)
        pos = _add(p0, d)
    else:
        pos = tuple(xyz)
    if down_yaw_deg is not None:
        R = down_mat(math.radians(down_yaw_deg))
    elif rpy_deg is not None:
        R = rpy_to_mat(*(math.radians(a) for a in rpy_deg))
    else:
        R = R0
    return (pos, R)
