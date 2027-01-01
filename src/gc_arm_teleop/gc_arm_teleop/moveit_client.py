"""move_group(MoveIt) 호출 공용 노드: 현재 자세 조회, 직교 경로, 자유 경로 플래닝, 미리보기, 실행.

demo_motion, move_to가 함께 씀. ROS 메시지 변환 외의 계산은 motion_plan(ROS 비의존)에 둔다.
"""

import math
import os

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, DisplayTrajectory, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint, RobotState, RobotTrajectory)
from moveit_msgs.srv import GetCartesianPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from gc_arm_teleop import motion_plan as mp
from gc_arm_teleop.mapping import JOINT_NAMES

GROUP = 'arm'
BASE = 'base_link'
TCP = 'tcp'        # SRDF 그룹 끝 (joints.yaml geometry.tcp_z)
DWELL_S = 0.3      # 직교 구간 사이 정지 시간


class MotionError(RuntimeError):
    pass


def joint_vmax():
    """joints.yaml의 max_velocity_deg_s [rad/s] (없으면 60°/s)"""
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


def _error_text(code: int) -> str:
    names = {v: k for k, v in vars(MoveItErrorCodes).items() if k.isupper() and isinstance(v, int)}
    return f'{names.get(code, "?")}({code})'


class MoveItClient(Node):

    def __init__(self, name='gc_arm_motion'):
        super().__init__(name)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.exec = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.move = ActionClient(self, MoveGroup, '/move_action')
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

    # ------------------------------------------------------------ 상태
    def current_pose(self, link=TCP) -> mp.Pose:
        ok = self.spin_until(lambda: self.tf.can_transform(BASE, link, Time()), 5.0)
        if not ok:
            raise MotionError(f'TF {BASE}→{link} 없음 (robot_state_publisher 실행·URDF 갱신 확인)')
        t = self.tf.lookup_transform(BASE, link, Time()).transform
        q = t.rotation
        return ((t.translation.x, t.translation.y, t.translation.z), mp.quat_to_mat((q.x, q.y, q.z, q.w)))

    def current_joints(self):
        if not self.spin_until(lambda: self._js is not None, 5.0):
            raise MotionError('/joint_states 없음')
        pos = dict(zip(self._js.name, self._js.position))
        missing = [n for n in JOINT_NAMES if n not in pos]
        if missing:
            raise MotionError(f'/joint_states에 {missing} 없음')
        return [pos[n] for n in JOINT_NAMES]

    # ------------------------------------------------------------ 직교 경로
    def cartesian(self, start_joints, poses, link=TCP):
        """구간 하나: (관절 이름, 관절 경로점 목록) — 첫 점 = 시작 자세. 불가능하면 MotionError"""
        if not self.cart.wait_for_service(timeout_sec=5.0):
            raise MotionError('/compute_cartesian_path 없음 (move_group 실행 확인)')
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE
        req.start_state = RobotState()
        req.start_state.joint_state.name = list(JOINT_NAMES)
        req.start_state.joint_state.position = list(start_joints)
        req.group_name = GROUP
        req.link_name = link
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
            raise MotionError('경로 계산 응답 없음')
        if res.error_code.val != MoveItErrorCodes.SUCCESS or res.fraction < 0.999:
            raise MotionError(f'직선 경로의 {res.fraction * 100:.1f}%만 가능 (도달 범위·관절 한계·충돌·자세 뒤집힘)')
        jt = res.solution.joint_trajectory
        return jt.joint_names, [list(p.positions) for p in jt.points]

    def cartesian_trajectory(self, start_joints, segments, scale, link=TCP):
        """직교 구간들 → 시간 배분된 JointTrajectory (구간 사이 정지). 반환 (궤적, 경로점, 시각)"""
        vmax = joint_vmax()
        names, all_pos, all_t, all_v = None, [], [], []
        joints = list(start_joints)
        t_off = 0.0
        for seg in segments:
            names_s, pos = self.cartesian(joints, seg, link)
            if names is None:
                names = names_s
            elif names_s != names:
                raise MotionError('구간마다 관절 순서가 다름')
            times, vels = mp.retime(pos, [vmax.get(n, 1.0) for n in names], scale)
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

    # ------------------------------------------------------------ 자유 경로 (OMPL, 충돌 회피)
    def plan_pose(self, target: mp.Pose, scale, link=TCP, pos_tol=0.001, rot_tol=0.01, planning_time=5.0):
        """목표 자세까지 플래닝만 (실행 X). 반환 JointTrajectory (MoveIt 시간 배분, 속도 배율 scale)"""
        if not self.move.wait_for_server(timeout_sec=5.0):
            raise MotionError('/move_action 없음 (move_group 실행 확인)')
        (x, y, z), _ = target
        pose = to_pose_msg(target)
        pc = PositionConstraint()
        pc.header.frame_id = BASE
        pc.link_name = link
        pc.constraint_region = BoundingVolume(
            primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])],
            primitive_poses=[Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(w=1.0))])
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = BASE
        oc.link_name = link
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = rot_tol
        oc.weight = 1.0
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = GROUP
        r.num_planning_attempts = 5
        r.allowed_planning_time = planning_time
        r.max_velocity_scaling_factor = scale
        r.max_acceleration_scaling_factor = scale
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(position_constraints=[pc], orientation_constraints=[oc])]
        goal.planning_options.plan_only = True
        fut = self.move.send_goal_async(goal)
        self.spin_until(fut.done, 10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            raise MotionError('플래닝 요청 거부됨')
        res_fut = handle.get_result_async()
        self.spin_until(res_fut.done, planning_time * 5 + 10.0)
        if not res_fut.done():
            raise MotionError('플래닝 응답 없음')
        res = res_fut.result().result
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MotionError(f'플래닝 실패 {_error_text(res.error_code.val)} '
                              '(도달 불가·관절 한계·충돌 — 좌표나 자세를 바꿔 보세요)')
        return res.planned_trajectory.joint_trajectory

    # ------------------------------------------------------------ 미리보기·실행
    def preview(self, start_joints, jt):
        msg = DisplayTrajectory()
        msg.trajectory_start.joint_state.name = list(JOINT_NAMES)
        msg.trajectory_start.joint_state.position = list(start_joints)
        msg.trajectory.append(RobotTrajectory(joint_trajectory=jt))
        self.display.publish(msg)

    def execute(self, jt):
        if not self.exec.wait_for_server(timeout_sec=5.0):
            raise MotionError('/execute_trajectory 없음 (move_group 실행 확인)')
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = RobotTrajectory(joint_trajectory=jt)
        fut = self.exec.send_goal_async(goal)
        self.spin_until(fut.done, 10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            raise MotionError('실행 거부됨')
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
            raise MotionError(f'실행 실패 {_error_text(code)}')


def trajectory_duration(jt) -> float:
    if not jt.points:
        return 0.0
    d = jt.points[-1].time_from_start
    return d.sec + d.nanosec * 1e-9


def confirm(prompt='실행할까요? [y/N] ') -> bool:
    return input(prompt).strip().lower() == 'y'
