"""키보드 조그 노드 (터미널에서 직접 키 입력).

  ros2 launch gc_arm_moveit_config servo.launch.py mock_all:=true
  ros2 run gc_arm_teleop keyboard_jog
"""

import os
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node

from gc_arm_teleop.mapping import handle_key, HELP, JogState
from gc_arm_teleop.servo_client import ServoClient


def read_key(timeout: float):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None
    ch = os.read(sys.stdin.fileno(), 1).decode(errors='ignore')
    if ch == '\x1b':  # 방향키 등 이스케이프 시퀀스는 무시
        while select.select([sys.stdin], [], [], 0.001)[0]:
            os.read(sys.stdin.fileno(), 1)
        return None
    return ch


def main(args=None):
    if not sys.stdin.isatty():
        print('keyboard_jog는 터미널에서 직접 실행해야 합니다 (ros2 run gc_arm_teleop keyboard_jog).')
        return
    rclpy.init(args=args)
    node = Node('gc_arm_keyboard_jog')
    servo = ServoClient(node)
    state = JogState()

    print('Servo 노드 대기 중 (/servo_node) ...')
    if not servo.wait_for_servo(10.0):
        print('Servo 서비스가 없습니다. servo.launch.py가 실행 중인지 확인하세요.')
        node.destroy_node()
        rclpy.shutdown()
        return
    servo.unpause()
    print(HELP)
    print(f'모드: 직교, 기준 좌표: {state.frame}, 속도 배율 {state.speed:.1f}')

    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = read_key(0.05)
            rclpy.spin_once(node, timeout_sec=0.0)
            if key is None:
                continue
            if key == '\x03':  # Ctrl+C
                break
            cmd = handle_key(state, key.lower() if key.isalpha() else key)
            if cmd.message:
                print(cmd.message)
            if cmd.kind == 'twist':
                servo.twist(cmd.twist, cmd.frame)
            elif cmd.kind == 'joint':
                servo.joint(cmd.joint_name, cmd.joint_velocity)
            elif cmd.kind == 'stop':
                servo.stop(state.frame)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        servo.stop(state.frame)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
