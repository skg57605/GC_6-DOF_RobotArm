"""관절 상태 모니터 노드.

/dynamic_joint_states(joint_state_broadcaster)를 받아 터미널 표로 보여 주고,
/diagnostics(diagnostic_msgs)로도 발행한다 (rqt_robot_monitor에서 확인 가능).
RViz용으로 /gc_arm/status_markers(MarkerArray)를 발행 (RViz 글꼴 제약으로 ASCII): 각 관절 옆 라벨(각도·온도·전류, 상태별 색)과
로봇 옆 요약 표. (MKS 관절은 온도·전류를 제공하지 않아 각도만 표시. 전압은 현재 프로토콜로 읽지 않음)

  ros2 run gc_arm_monitor gc_arm_monitor
  ros2 run gc_arm_monitor gc_arm_monitor --ros-args -p temp_warn:=60.0 -p display:=false
"""

import sys

from control_msgs.msg import DynamicJointState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from gc_arm_monitor.model import (CRIT, format_table, HealthModel, joint_label, LEVEL_RGBA, OK, STALE,
                                  summary_lines, Thresholds, WARN)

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
        self.markers = self.declare_parameter('markers', True).value
        self.label_size = self.declare_parameter('label_size', 0.022).value   # [m] 글자 높이
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.marker_pub = self.create_publisher(MarkerArray, '/gc_arm/status_markers', 10)
        self.create_timer(0.2, self.on_markers)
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


    def on_markers(self):
        if not self.markers:
            return
        now = self.now()
        rows = self.model.rows(now)
        if not rows:
            return
        # stamp = 0: RViz가 '가장 최근 TF'로 변환. 현재 시각을 넣으면 TF(robot_state_publisher)보다 앞서
        # 'extrapolation into the future'로 마커가 한 주기씩 실패 → Error/OK 반복·깜빡임 (실기 확인)
        arr = MarkerArray()
        for i, r in enumerate(rows):
            m = Marker()
            m.frame_locked = True  # 링크가 움직이면 라벨도 따라감
            # jointN의 자식 링크 linkN 원점 = 관절축 위. 축 방향(z)으로 살짝 띄워 링크와 겹치지 않게
            m.header.frame_id = 'link' + r['name'][len('joint'):] if r['name'].startswith('joint') else r['name']
            m.ns = 'joint_labels'
            m.id = i
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD
            m.pose.position.z = 0.07
            m.pose.orientation.w = 1.0
            m.scale.z = self.label_size
            m.color.r, m.color.g, m.color.b, m.color.a = LEVEL_RGBA[r['level']]
            m.text = joint_label(r)
            m.lifetime = Duration(seconds=1.0).to_msg()
            arr.markers.append(m)
        s = Marker()
        s.header.frame_id = self.base_frame
        s.ns = 'summary'
        s.id = 0
        s.type = Marker.TEXT_VIEW_FACING
        s.action = Marker.ADD
        s.pose.position.y = -0.45
        s.pose.position.z = 0.6
        s.pose.orientation.w = 1.0
        s.scale.z = self.label_size
        s.color.r, s.color.g, s.color.b, s.color.a = LEVEL_RGBA[self.model.worst_level(now)]
        s.text = '\n'.join(summary_lines(rows))
        s.lifetime = Duration(seconds=1.0).to_msg()
        arr.markers.append(s)
        self.marker_pub.publish(arr)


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
