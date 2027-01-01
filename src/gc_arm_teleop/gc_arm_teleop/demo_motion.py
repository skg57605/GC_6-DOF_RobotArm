"""데모 동작: 현재 자세에서 시작해 MoveIt 직교 경로로 정해진 동작을 수행.

  # TCP(툴 중심점, joints.yaml tcp_z)를 고정하고 툴 축을 15° 원뿔로 한 바퀴 (한 점 기준 회전)
  ros2 run gc_arm_teleop demo_motion pivot
  ros2 run gc_arm_teleop demo_motion pivot --tip 0.05 --cone 20 --loops 2 --scale 0.3   # TCP보다 5 cm 앞 점

  # 툴 자세 고정, 현재 TCP 위치 중심 반지름 5 cm 수평 원
  ros2 run gc_arm_teleop demo_motion circle --radius 0.05 --plane horizontal

move_group(MoveIt)이 실행 중이어야 함 (moveit.launch.py 또는 servo.launch.py).
시작 자세는 SRDF의 demo_center 권장 (손목이 가동범위 중앙). ready/above_front는 J5가 한계 근처라
pivot이 불가능하거나 여유가 거의 없음.
순서: 경로 계산 → RViz에 미리보기(/display_planned_path) → 확인 후 실행. 경로의 일부라도 불가능하면
(도달 불가·관절 한계·충돌) 실행하지 않음. 실행 중 중지는 Ctrl+C (궤적 취소).
"""

import argparse
import math
import sys

import rclpy
from rclpy.utilities import remove_ros_args

from gc_arm_teleop import motion_plan as mp
from gc_arm_teleop.moveit_client import confirm, MotionError, MoveItClient


def main():
    argv = remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser(description='데모 동작 (pivot: 한 점 기준 회전 | circle: 원 그리기)')
    sub = ap.add_subparsers(dest='motion', required=True)
    pv = sub.add_parser('pivot', help='툴 끝점을 고정하고 툴 축을 원뿔로 회전')
    pv.add_argument('--tip', type=float, default=0.0, help='고정점: TCP에서 툴 z축 방향으로 더 나간 거리 [m]')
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
    node = MoveItClient('gc_arm_demo_motion')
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
        jt, pos, times = node.cartesian_trajectory(start_joints, segs, args.scale)
        peak = math.degrees(mp.peak_joint_velocity(pos, times))
        print(f'경로점 {len(pos)}개, 소요 {times[-1]:.1f} s, 최대 관절 속도 {peak:.0f}°/s')
        node.preview(start_joints, jt)
        print('RViz에 미리보기 표시 (MotionPlanning → Planned Path)')
        if not args.yes:
            if not confirm():
                print('취소')
                return
        node.execute(jt)
        print('완료')
    except KeyboardInterrupt:
        pass
    except (MotionError, RuntimeError) as e:
        print(f'중단: {e}')
        sys.exit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
