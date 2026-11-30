"""관절 상태 모니터 노드.

/dynamic_joint_states(joint_state_broadcaster)를 받아 터미널 표로 보여 주고,
/diagnostics(diagnostic_msgs)로도 발행한다 (rqt_robot_monitor에서 확인 가능).

  ros2 run gc_arm_monitor gc_arm_monitor
  ros2 run gc_arm_monitor gc_arm_monitor --ros-args -p temp_warn:=60.0 -p display:=false
"""

import sys

from control_msgs.msg import DynamicJointState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node

from gc_arm_monitor.model import CRIT, format_table, HealthModel, OK, STALE, Thresholds, WARN

_DIAG_LEVEL = {OK: DiagnosticStatus.OK, WARN: DiagnosticStatus.WARN,
               CRIT: DiagnosticStatus.ERROR, STALE: DiagnosticStatus.STALE}


class MonitorNode(Node):

    def __init__(self):
        super().__init__('gc_arm_monitor')
        th = Thresholds(
            temp_warn=self.declare_parameter('temp_warn', 65.0).value,
            temp_crit=self.declare_parameter('temp_crit', 75.0).value,
            current_warn=self.declare_parameter('current_warn', 5.0).value,
            current_crit=self.declare_parameter('current_crit', 10.0).value,
            stale_s=self.declare_parameter('stale_s', 0.5).value,
        )
        self.display = self.declare_parameter('display', True).value
        self.model = HealthModel(th)
        self.create_subscription(DynamicJointState, '/dynamic_joint_states', self.on_state, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(0.2, self.on_display)
        self.create_timer(1.0, self.on_diagnostics)
        self._last_worst = OK

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg: DynamicJointState):
        interfaces = [(iv.interface_names, iv.values) for iv in msg.interface_values]
        self.model.update(msg.joint_names, interfaces, self.now())

    def on_display(self):
        now = self.now()
        rows = self.model.rows(now)
        worst = self.model.worst_level(now)
        if worst != self._last_worst and worst in (WARN, CRIT):
            bad = [f"{r['name']}({', '.join(r['reasons'])})" for r in rows if r['level'] == worst]
            self.get_logger().warn(f"상태 {'경고' if worst == WARN else '위험'}: {'; '.join(bad)}")
        self._last_worst = worst
        if not self.display:
            return
        sys.stdout.write('\033[H\033[2J')  # 화면 지우기
        if not rows:
            sys.stdout.write('/dynamic_joint_states 대기 중... (ros2_control과 joint_state_broadcaster 실행 확인)\n')
        else:
            sys.stdout.write('GC 6축 로봇팔 관절 상태  (Ctrl+C 종료)\n\n')
            sys.stdout.write(format_table(rows, color=True) + '\n')
        sys.stdout.flush()

    def on_diagnostics(self):
        now = self.now()
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for r in self.model.rows(now):
            st = DiagnosticStatus()
            st.level = _DIAG_LEVEL[r['level']]
            st.name = f"gc_arm/{r['name']}"
            st.hardware_id = r['name']
            st.message = ', '.join(r['reasons']) or 'OK'
            for key in ('position_deg', 'velocity_deg_s', 'current', 'temperature', 'rate_hz', 'age_ms'):
                val = r[key]
                st.values.append(KeyValue(key=key, value='-' if val is None else f'{val:.3f}'))
            arr.status.append(st)
        self.diag_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
