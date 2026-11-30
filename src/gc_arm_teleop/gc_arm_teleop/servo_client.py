"""MoveIt Servo 입력 발행·서비스 호출 공통 부분."""

from control_msgs.msg import JointJog
from geometry_msgs.msg import TwistStamped
from moveit_msgs.srv import ServoCommandType
from rclpy.node import Node
from std_srvs.srv import SetBool

SERVO_NS = '/servo_node'


class ServoClient:

    def __init__(self, node: Node):
        self.node = node
        self.twist_pub = node.create_publisher(TwistStamped, f'{SERVO_NS}/delta_twist_cmds', 10)
        self.joint_pub = node.create_publisher(JointJog, f'{SERVO_NS}/delta_joint_cmds', 10)
        self.mode_cli = node.create_client(ServoCommandType, f'{SERVO_NS}/switch_command_type')
        self.pause_cli = node.create_client(SetBool, f'{SERVO_NS}/pause_servo')
        self.current_type = None

    def wait_for_servo(self, timeout_sec: float = 10.0) -> bool:
        return self.mode_cli.wait_for_service(timeout_sec=timeout_sec)

    def unpause(self):
        if self.pause_cli.service_is_ready():
            self.pause_cli.call_async(SetBool.Request(data=False))

    def set_type(self, command_type: int):
        if self.current_type == command_type:
            return
        req = ServoCommandType.Request()
        req.command_type = command_type
        self.mode_cli.call_async(req)
        self.current_type = command_type

    def twist(self, values, frame: str):
        self.set_type(ServoCommandType.Request.TWIST)
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = frame
        (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z,
         msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z) = [float(v) for v in values]
        self.twist_pub.publish(msg)

    def joint(self, name: str, velocity: float):
        self.set_type(ServoCommandType.Request.JOINT_JOG)
        msg = JointJog()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.joint_names = [name]
        msg.velocities = [float(velocity)]
        self.joint_pub.publish(msg)

    def stop(self, frame: str = 'base_link'):
        """현재 모드로 0 명령 1회 (즉시 정지 요청)."""
        if self.current_type == ServoCommandType.Request.JOINT_JOG:
            msg = JointJog()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            self.joint_pub.publish(msg)
        else:
            self.twist([0.0] * 6, frame)
