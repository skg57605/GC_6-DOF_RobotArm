"""좌표 이동: TCP(툴 중심점)를 base_link 좌표로 지정한 위치·자세로 이동.

  ros2 run gc_arm_teleop move_to --where                       # 현재 TCP 좌표·관절 출력
  ros2 run gc_arm_teleop move_to 0.30 0.00 0.20                # 자세 유지, 위치만 (m)
  ros2 run gc_arm_teleop move_to 300 0 200 --mm --down         # 툴 아래 방향 (툴 x = +X)
  ros2 run gc_arm_teleop move_to 300 0 200 --mm --down 45      # 툴 아래, 툴 x를 45° 돌림
  ros2 run gc_arm_teleop move_to 0.3 0.1 0.25 --rpy 180 0 90   # roll pitch yaw [deg]
  ros2 run gc_arm_teleop move_to 0 0 -50 --mm --rel --linear   # 현재 위치에서 5 cm 아래로 직선
  ros2 run gc_arm_teleop move_to 0 0 30 --mm --rel --tool --linear  # 툴 z축 방향으로 3 cm 전진

좌표: base_link 기준, 바닥(베이스 밑면) z = 0, +X 정면, +Y 왼쪽. TCP = 플랜지 + tcp_z(joints.yaml).
경로: 기본은 자유 경로(MoveIt OMPL, 충돌 회피 — 관절 공간에서 움직여 TCP가 곡선을 그릴 수 있음).
      --linear는 TCP 직선 (도중에 불가능한 구간이 있으면 실행 안 함).
순서: 계산 → RViz 미리보기 → 확인(y) → 실행 → 도착 좌표와 오차 출력. 실행 중 Ctrl+C = 취소.
move_group(MoveIt)이 실행 중이어야 함 (moveit.launch.py 또는 servo.launch.py).
"""

import argparse
import math
import sys

import rclpy
from rclpy.utilities import remove_ros_args

from gc_arm_teleop import motion_plan as mp
from gc_arm_teleop.mapping import JOINT_NAMES
from gc_arm_teleop.moveit_client import confirm, MotionError, MoveItClient, trajectory_duration

MIN_Z = 0.03  # [m] TCP 목표 최저 높이 (바닥 = 베이스 밑면). --allow-low로 해제


def parse_args(argv):
    ap = argparse.ArgumentParser(description='TCP 좌표 이동 (base_link 기준)')
    ap.add_argument('xyz', nargs='*', type=float, help='X Y Z (기본 m, --mm이면 mm)')
    ap.add_argument('--where', action='store_true', help='현재 TCP 좌표와 관절 각도만 출력')
    ap.add_argument('--mm', action='store_true', help='X Y Z를 mm로 입력')
    ap.add_argument('--rel', action='store_true', help='X Y Z = 현재 TCP 위치에서의 이동량')
    ap.add_argument('--tool', action='store_true', help='--rel 이동량을 툴 축 기준으로 (예: z = 툴 방향 전진)')
    ori = ap.add_mutually_exclusive_group()
    ori.add_argument('--down', nargs='?', type=float, const=0.0, metavar='YAW',
                     help='툴 z축이 아래를 향함. YAW [deg] = 툴 x축의 수평 방향 (기본 0 = +X)')
    ori.add_argument('--rpy', nargs=3, type=float, metavar=('R', 'P', 'Y'), help='자세 roll pitch yaw [deg]')
    ap.add_argument('--linear', action='store_true', help='TCP 직선 경로 (기본: 자유 경로)')
    ap.add_argument('--scale', type=float, default=0.2, help='관절 최대속도 대비 배율 (0~1, 기본 0.2)')
    ap.add_argument('--allow-low', action='store_true', help=f'TCP 높이 {MIN_Z * 1000:.0f} mm 미만 허용')
    ap.add_argument('--yes', action='store_true', help='확인 없이 바로 실행')
    args = ap.parse_args(argv)
    if not args.where and len(args.xyz) != 3:
        ap.error('X Y Z 세 값이 필요 (또는 --where)')
    if args.tool and not args.rel:
        ap.error('--tool은 --rel과 함께')
    if not 0.0 < args.scale <= 1.0:
        ap.error('--scale은 0~1')
    return args


def target_pose(args, current: mp.Pose) -> mp.Pose:
    k = 0.001 if args.mm else 1.0
    return mp.resolve_target(current, tuple(v * k for v in args.xyz), rel=args.rel, tool=args.tool,
                             down_yaw_deg=args.down, rpy_deg=args.rpy)


def main():
    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = MoveItClient('gc_arm_move_to')
    try:
        current = node.current_pose()
        joints = node.current_joints()
        print(f'현재   {mp.format_pose(current)}')
        if args.where:
            print('관절   ' + '  '.join(f'{n[-1]}:{math.degrees(q):7.1f}' for n, q in zip(JOINT_NAMES, joints)) + ' deg')
            return
        target = target_pose(args, current)
        print(f'목표   {mp.format_pose(target)}')
        if target[0][2] < MIN_Z and not args.allow_low:
            raise MotionError(f'TCP 목표 높이 {target[0][2] * 1000:.0f} mm < {MIN_Z * 1000:.0f} mm (바닥 근처). '
                              '의도한 것이면 --allow-low')
        dist = math.dist(current[0], target[0])
        rot = math.degrees(mp.rotation_angle(current[1], target[1]))
        print(f'이동   거리 {dist * 1000:.1f} mm, 회전 {rot:.1f} deg, {"직선" if args.linear else "자유 경로"}')
        if args.linear:
            # 직선 구간 하나 (MoveIt이 5 mm 간격으로 보간)
            jt, _, _ = node.cartesian_trajectory(joints, [[target]], args.scale)
        else:
            jt = node.plan_pose(target, args.scale)
        print(f'계산 완료: 경로점 {len(jt.points)}개, 소요 {trajectory_duration(jt):.1f} s')
        node.preview(joints, jt)
        print('RViz에 미리보기 표시 (MotionPlanning → Planned Path)')
        if not args.yes and not confirm():
            print('취소')
            return
        node.execute(jt)
        # 도착 확인 (관절 피드백 기준 = 모델상 위치. 실제 기구 오차는 포함되지 않음)
        node.spin_until(lambda: False, 0.3)
        arrived = node.current_pose()
        err = math.dist(arrived[0], target[0]) * 1000
        rerr = math.degrees(mp.rotation_angle(arrived[1], target[1]))
        print(f'도착   {mp.format_pose(arrived)}')
        print(f'오차   위치 {err:.2f} mm, 자세 {rerr:.2f} deg (관절 피드백 기준)')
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
