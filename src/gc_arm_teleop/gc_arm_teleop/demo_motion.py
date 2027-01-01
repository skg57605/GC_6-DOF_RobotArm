"""데모 동작: 현재 자세에서 시작해 MoveIt 직교 경로로 정해진 동작을 수행.

  # 툴 끝(플랜지 앞 10 cm)을 고정하고 툴 축을 15° 원뿔로 한 바퀴 (한 점 기준 회전)
  ros2 run gc_arm_teleop demo_motion pivot
  ros2 run gc_arm_teleop demo_motion pivot --tip 0.15 --cone 20 --loops 2 --scale 0.3

  # 툴 자세 고정, 현재 위치 중심 반지름 5 cm 수평 원
  ros2 run gc_arm_teleop demo_motion circle --radius 0.05 --plane horizontal

move_group(MoveIt)이 실행 중이어야 함 (moveit.launch.py 또는 servo.launch.py).
시작 자세는 SRDF의 demo_center 권장 (손목이 가동범위 중앙). ready/above_front는 J5가 한계 근처라
pivot이 불가능하거나 여유가 거의 없음.
순서: 경로 계산 → RViz에 미리보기(/display_planned_path) → 확인 후 실행. 경로의 일부라도 불가능하면
(도달 불가·관절 한계·충돌) 실행하지 않음. 실행 중 중지는 Ctrl+C (궤적 취소).
"""

import argparse
import os
import sys

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import DisplayTrajectory, MoveItErrorCodes, RobotState, RobotTrajectory
from moveit_msgs.srv import GetCartesianPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from gc_arm_teleop import motion_plan as mp
from gc_arm_teleop.mapping import JOINT_NAMES

GROUP = 'arm'
BASE = 'base_link'
TIP_LINK = 'tool0'
DWELL_S = 0.3  # 구간 사이 정지 시간


def joint_vmax():
    """joints.yaml의 max_velocity_deg_s [rad/s] (없으면 60°/s)"""
    import math
    vmax = {n: math.radians(60.0) for n in JOINT_NAMES}
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('gc_arm_description'), 'config', 'joints.yaml')
        with open(path) as f:
            joints = yaml.safe_load(f).get('joints', {})
        for n in JOINT_NAMES:
            if n in joints and 'max_velocity_deg_s' in joints[n]:
                vmax[n] = math.radians(float(joints[n]['max_velocity_deg_s']))
    except Exception as e:  # noqa: BLE001 — 기본값으로 진행
        print(f'joints.yaml 읽기 실패, 기본 60°/s 사용: {e}')
    return vmax


def to_pose_msg(p: mp.Pose) -> Pose:
    (x, y, z), R = p
    qx, qy, qz, qw = mp.mat_to_quat(R)
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))


def to_duration(t: float) -> Duration:
    sec = int(t)
    return Duration(sec=sec, nanosec=int((t - sec) * 1e9))


class DemoMotion(Node):

    def __init__(self):
        super().__init__('gc_arm_demo_motion')
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.exec = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.display = self.create_publisher(DisplayTrajectory, '/display_planned_path', 1)
        self._js = None
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg):
        self._js = msg

    def spin_until(self, cond, timeout_s):
        end = self.get_clock().now().nanoseconds + int(timeout_s * 1e9)
        while not cond() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return cond()

    def current_pose(self) -> mp.Pose:
        ok = self.spin_until(lambda: self.tf.can_transform(BASE, TIP_LINK, Time()), 5.0)
        if not ok:
            raise RuntimeError(f'TF {BASE}→{TIP_LINK} 없음 (robot_state_publisher 실행 확인)')
        t = self.tf.lookup_transform(BASE, TIP_LINK, Time()).transform
        q = t.rotation
        return ((t.translation.x, t.translation.y, t.translation.z), mp.quat_to_mat((q.x, q.y, q.z, q.w)))

    def current_joints(self):
        if not self.spin_until(lambda: self._js is not None, 5.0):
            raise RuntimeError('/joint_states 없음')
        pos = dict(zip(self._js.name, self._js.position))
        missing = [n for n in JOINT_NAMES if n not in pos]
        if missing:
            raise RuntimeError(f'/joint_states에 {missing} 없음')
        return [pos[n] for n in JOINT_NAMES]

    def cartesian(self, start_joints, poses):
        """구간 하나: (관절 이름, 관절 경로점 목록) — 첫 점 = 시작 자세. 불가능하면 RuntimeError"""
        if not self.cart.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('/compute_cartesian_path 없음 (move_group 실행 확인)')
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE
        req.start_state = RobotState()
        req.start_state.joint_state.name = list(JOINT_NAMES)
        req.start_state.joint_state.position = list(start_joints)
        req.group_name = GROUP
        req.link_name = TIP_LINK
        req.waypoints = [to_pose_msg(p) for p in poses]
        req.max_step = 0.005
        req.jump_threshold = 0.0
        if hasattr(req, 'revolute_jump_threshold'):
            req.revolute_jump_threshold = 0.35  # 경로점 사이 관절 급변(자세 뒤집힘) 차단 [rad]
        req.avoid_collisions = True
        fut = self.cart.call_async(req)
        self.spin_until(fut.done, 30.0)
        res = fut.result()
        if res is None:
            raise RuntimeError('경로 계산 응답 없음')
        if res.error_code.val != MoveItErrorCodes.SUCCESS or res.fraction < 0.999:
            raise RuntimeError(f'경로의 {res.fraction * 100:.1f}%만 가능 (도달 범위·관절 한계·충돌) '
                               '→ 각도/반지름을 줄이거나 다른 자세에서 시작')
        jt = res.solution.joint_trajectory
        return jt.joint_names, [list(p.positions) for p in jt.points]

    def build(self, start_joints, segments, vmax, scale):
        names, all_pos, all_t, all_v = None, [], [], []
        joints = list(start_joints)
        t_off = 0.0
        for seg in segments:
            names_s, pos = self.cartesian(joints, seg)
            if names is None:
                names = names_s
            elif names_s != names:
                raise RuntimeError('구간마다 관절 순서가 다름')
            vm = [vmax.get(n, 1.0) for n in names]
            times, vels = mp.retime(pos, vm, scale)
            skip = 1 if all_pos else 0  # 이전 구간 끝점과 같은 첫 점 생략 (정지 시간만 추가)
            for i in range(skip, len(pos)):
                all_pos.append(pos[i])
                all_t.append(t_off + times[i])
                all_v.append(vels[i])
            t_off = all_t[-1] + DWELL_S
            joints = [dict(zip(names, pos[-1]))[n] for n in JOINT_NAMES]
        jt = JointTrajectory(joint_names=list(names))
        for p, t, v in zip(all_pos, all_t, all_v):
            jt.points.append(JointTrajectoryPoint(positions=p, velocities=v, time_from_start=to_duration(t)))
        return jt, all_pos, all_t

    def preview(self, start_joints, jt):
        msg = DisplayTrajectory()
        msg.trajectory_start.joint_state.name = list(JOINT_NAMES)
        msg.trajectory_start.joint_state.position = list(start_joints)
        msg.trajectory.append(RobotTrajectory(joint_trajectory=jt))
        self.display.publish(msg)

    def execute(self, jt):
        if not self.exec.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/execute_trajectory 없음 (move_group 실행 확인)')
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = RobotTrajectory(joint_trajectory=jt)
        fut = self.exec.send_goal_async(goal)
        self.spin_until(fut.done, 10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('실행 거부됨')
        res_fut = handle.get_result_async()
        try:
            while not res_fut.done():
                rclpy.spin_once(self, timeout_sec=0.1)
        except KeyboardInterrupt:
            print('\n중지 요청 → 궤적 취소')
            c = handle.cancel_goal_async()
            self.spin_until(c.done, 3.0)
            raise
        code = res_fut.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'실행 실패 (MoveIt 오류 코드 {code})')


def main():
    import math
    argv = remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser(description='데모 동작 (pivot: 한 점 기준 회전 | circle: 원 그리기)')
    sub = ap.add_subparsers(dest='motion', required=True)
    pv = sub.add_parser('pivot', help='툴 끝점을 고정하고 툴 축을 원뿔로 회전')
    pv.add_argument('--tip', type=float, default=0.10, help='고정점: 플랜지에서 툴 z축 방향 거리 [m]')
    pv.add_argument('--cone', type=float, default=15.0, help='툴 축 기울기 [deg]')
    ci = sub.add_parser('circle', help='툴 자세 고정, 현재 위치 중심 원')
    ci.add_argument('--radius', type=float, default=0.05, help='반지름 [m]')
    ci.add_argument('--plane', choices=['horizontal', 'tool'], default='horizontal',
                    help='horizontal: 바닥과 평행 | tool: 툴 x-y 평면')
    for p in (pv, ci):
        p.add_argument('--loops', type=float, default=1.0, help='반복 바퀴 수')
        p.add_argument('--scale', type=float, default=0.2, help='관절 최대속도 대비 배율 (0~1)')
        p.add_argument('--yes', action='store_true', help='확인 없이 바로 실행')
    args = ap.parse_args(argv)
    if not 0.0 < args.scale <= 1.0:
        ap.error('--scale은 0~1')

    rclpy.init()
    node = DemoMotion()
    try:
        start = node.current_pose()
        start_joints = node.current_joints()
        if args.motion == 'pivot':
            if not 0.0 < args.cone <= 45.0:
                raise RuntimeError('--cone은 0~45°')
            segs = mp.pivot_segments(start, args.tip, args.cone, args.loops)
            P = mp.pivot_point(start, args.tip)
            desc = (f'pivot: 고정점 ({P[0]:.3f}, {P[1]:.3f}, {P[2]:.3f}) m, 기울기 {args.cone:.0f}°, '
                    f'{args.loops:g}바퀴')
        else:
            if not 0.0 < args.radius <= 0.2:
                raise RuntimeError('--radius는 0~0.2 m')
            segs = mp.circle_segments(start, args.radius, args.loops, args.plane)
            c = start[0]
            desc = (f'circle: 중심 ({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}) m, 반지름 {args.radius * 100:.0f} cm, '
                    f'{args.plane}, {args.loops:g}바퀴')
        print(desc)
        print('경로 계산 중...')
        jt, pos, times = node.build(start_joints, segs, joint_vmax(), args.scale)
        peak = math.degrees(mp.peak_joint_velocity(pos, times))
        print(f'경로점 {len(pos)}개, 소요 {times[-1]:.1f} s, 최대 관절 속도 {peak:.0f}°/s')
        node.preview(start_joints, jt)
        print('RViz에 미리보기 표시 (MotionPlanning → Planned Path)')
        if not args.yes:
            ans = input('실행할까요? [y/N] ').strip().lower()
            if ans != 'y':
                print('취소')
                return
        node.execute(jt)
        print('완료')
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print(f'중단: {e}')
        sys.exit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
