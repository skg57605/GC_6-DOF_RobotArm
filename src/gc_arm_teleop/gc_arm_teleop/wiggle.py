"""관절 동시 구동 시험: 현재 위치에서 ±진폭만큼 왕복 (영점 미보정 상태에서도 안전).

  ros2 run gc_arm_teleop wiggle                       # 전 관절 ±5°, 구간 2 s, 1회
  ros2 run gc_arm_teleop wiggle --joints joint5       # 한 관절만
  ros2 run gc_arm_teleop wiggle --amp 10 --leg 3 --cycles 2
"""

import argparse
import sys

from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from gc_arm_teleop.mapping import JOINT_NAMES
from gc_arm_teleop.wiggle_plan import peak_velocity_deg_s, plan_wiggle

ACTION = '/arm_controller/follow_joint_trajectory'


def wait_joint_state(node: Node, timeout_s: float = 5.0):
    box = {}
    sub = node.create_subscription(JointState, '/joint_states', lambda m: box.setdefault('m', m), 10)
    end = node.get_clock().now().nanoseconds + int(timeout_s * 1e9)
    while 'm' not in box and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return box.get('m')


def main():
    argv = remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser(description='현재 위치 기준 ±진폭 왕복 시험')
    ap.add_argument('--amp', type=float, default=5.0, help='진폭 [deg] (관절 기준)')
    ap.add_argument('--leg', type=float, default=2.0, help='구간 시간 [s]')
    ap.add_argument('--cycles', type=int, default=1)
    ap.add_argument('--joints', default=','.join(JOINT_NAMES), help='쉼표로 구분 (예: joint2,joint5)')
    ap.add_argument('--yes', action='store_true', help='확인 질문 생략')
    args = ap.parse_args(argv)
    selected = [j.strip() for j in args.joints.split(',') if j.strip()]
    unknown = [j for j in selected if j not in JOINT_NAMES]
    if unknown:
        print(f'알 수 없는 관절: {unknown}')
        return 1

    rclpy.init()
    node = Node('gc_arm_wiggle')
    try:
        js = wait_joint_state(node)
        if js is None:
            print('/joint_states 수신 없음 — ros2_control(gc_arm.launch.py) 실행 확인')
            return 1
        try:
            q0 = [js.position[list(js.name).index(n)] for n in JOINT_NAMES]
        except ValueError as e:
            print(f'/joint_states에 관절이 없음: {e}')
            return 1
        active = [n in selected for n in JOINT_NAMES]
        points = plan_wiggle(q0, active, args.amp, args.leg, args.cycles)

        print(f'대상 관절: {", ".join(selected)}')
        print(f'진폭 ±{args.amp:.1f}° (관절), 구간 {args.leg:.1f} s, {args.cycles}회, '
              f'최대 속도 약 {peak_velocity_deg_s(args.amp, args.leg):.1f}°/s, 총 {points[-1][0]:.1f} s')
        if not args.yes:
            if input('주변을 비우고 비상정지를 손에 둔 뒤 Enter (취소: q): ').strip().lower() == 'q':
                return 0

        client = ActionClient(node, FollowJointTrajectory, ACTION)
        if not client.wait_for_server(timeout_sec=5.0):
            print(f'{ACTION} 없음 — arm_controller 활성 확인')
            return 1
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        for t, q in points:
            p = JointTrajectoryPoint()
            p.positions = q
            p.velocities = [0.0] * len(q)
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(p)

        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut)
        handle = fut.result()
        if not handle.accepted:
            print('궤적 거부됨 (컨트롤러 로그 확인)')
            return 1
        print('실행 중... (Ctrl+C로 중단하면 현재 위치에서 정지)')
        res_fut = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(node, res_fut)
        except KeyboardInterrupt:
            handle.cancel_goal_async()
            print('취소 요청')
            return 1
        res = res_fut.result().result
        ok = res.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        print('완료' if ok else f'실패: error_code={res.error_code} {res.error_string}')
        return 0 if ok else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
