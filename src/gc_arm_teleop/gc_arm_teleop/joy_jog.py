"""게임패드 조그 노드 (직교 이동). 데드맨 버튼(기본 LB)을 누르고 있을 때만 움직인다.

  ros2 run joy joy_node --ros-args -p autorepeat_rate:=50.0
  ros2 run gc_arm_teleop joy_jog
  # 패드 배치가 다르면: ros2 run gc_arm_teleop joy_jog --ros-args -p deadman_button:=5 ...
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from gc_arm_teleop.mapping import FRAMES, joy_to_twist, JoyMapping
from gc_arm_teleop.servo_client import ServoClient


class JoyJog(Node):

    def __init__(self):
        super().__init__('gc_arm_joy_jog')
        d = JoyMapping()
        self.m = JoyMapping(**{k: self.declare_parameter(k, getattr(d, k)).value
                               for k in d.__dataclass_fields__})
        self.speed = self.declare_parameter('speed', 0.5).value
        self.frame = self.declare_parameter('frame', FRAMES[0]).value
        self.servo = ServoClient(self)
        self.engaged = False
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.get_logger().info(
            f'게임패드 조그: 버튼 {self.m.deadman_button}(데드맨)을 누른 채 스틱 조작, 기준 좌표 {self.frame}')

    def on_joy(self, msg: Joy):
        twist = joy_to_twist(msg.axes, msg.buttons, self.m, self.speed)
        if twist is None:
            if self.engaged:
                self.servo.stop(self.frame)
                self.engaged = False
            return
        if not self.engaged:
            self.servo.unpause()
            self.engaged = True
        self.servo.twist(twist, self.frame)


def main(args=None):
    rclpy.init(args=args)
    node = JoyJog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.servo.stop(node.frame)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
