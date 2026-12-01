# GC 6축 로봇팔 작업 환경 — ~/.bashrc에 아래 한 줄만 넣으면 됩니다:
#   source ~/GC_6-DOF_RobotArm/scripts/gc_arm_env.bash
#
# 저장소 위치를 스크립트 위치에서 자동으로 찾으므로 경로를 직접 적을 필요가 없습니다.
# 제공 명령: gc_build, gc_can_up, gc_check, gc_cd

GC_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GC_WS

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
else
  echo "[gc_arm] /opt/ros/jazzy/setup.bash 없음 — ROS 2 Jazzy 설치 확인"
fi

if [ -f "$GC_WS/install/setup.bash" ]; then
  source "$GC_WS/install/setup.bash"
else
  echo "[gc_arm] 아직 빌드되지 않았습니다 → gc_build"
fi

# 워크스페이스 이동
gc_cd() { cd "$GC_WS" || return; }

# 빌드 후 바로 다시 불러오기. 인자는 colcon build에 그대로 전달 (예: gc_build --packages-select gc_arm_drivers)
gc_build() {
  (cd "$GC_WS" && colcon build --symlink-install "$@") && source "$GC_WS/install/setup.bash" \
    && echo "[gc_arm] 빌드 완료, 환경 갱신됨"
}

# CAN 인터페이스 올리기: candleLight(gs_usb)면 can0가 이미 있고, slcan이면 slcand로 생성
#   gc_can_up            → 1 Mbps
#   gc_can_up /dev/ttyACM1
gc_can_up() {
  local dev="${1:-}"
  if ! ip link show can0 >/dev/null 2>&1; then
    if [ -z "$dev" ]; then
      dev="$(ls /dev/ttyACM* 2>/dev/null | head -1)"
    fi
    if [ -z "$dev" ]; then
      echo "[gc_arm] can0도 /dev/ttyACM*도 없습니다 — CANable 연결 확인"
      return 1
    fi
    echo "[gc_arm] slcan 모드: $dev → can0"
    sudo slcand -o -c -s8 "$dev" can0 || return 1
    sleep 0.5
  else
    sudo ip link set can0 down 2>/dev/null
    sudo ip link set can0 type can bitrate 1000000 restart-ms 100 2>/dev/null  # gs_usb에서만 필요
  fi
  sudo ip link set can0 txqueuelen 1000 && sudo ip link set can0 up && \
    echo "[gc_arm] can0 UP" && ip -brief link show can0
}

# 지금 어느 코드가 실행되는지 확인 (다른 워크스페이스의 옛 사본이 덮어쓰고 있지 않은지)
gc_check() {
  echo "[gc_arm] 워크스페이스: $GC_WS"
  local pkg prefix bad=0
  for pkg in gc_arm_drivers gc_arm_hardware gc_arm_description gc_arm_bringup gc_arm_moveit_config gc_arm_monitor gc_arm_teleop; do
    prefix="$(ros2 pkg prefix "$pkg" 2>/dev/null)"
    if [ -z "$prefix" ]; then
      printf '  %-22s 없음 (gc_build 필요)\n' "$pkg"; bad=1
    elif [[ "$prefix" != "$GC_WS"* ]]; then
      printf '  %-22s ⚠️ 다른 위치: %s\n' "$pkg" "$prefix"; bad=1
    else
      printf '  %-22s OK\n' "$pkg"
    fi
  done
  if ip link show can0 >/dev/null 2>&1; then
    echo "  can0: $(ip -brief link show can0 | awk '{print $2}')"
  else
    echo "  can0: 없음 (gc_can_up)"
  fi
  [ $bad -eq 0 ] && echo "[gc_arm] 정상" || echo "[gc_arm] 위 항목 확인 필요 (다른 위치면 ~/.bashrc의 source 순서/옛 사본 확인)"
}
