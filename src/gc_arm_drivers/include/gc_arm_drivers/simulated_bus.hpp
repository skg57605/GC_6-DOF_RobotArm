#pragma once

#include <chrono>
#include <deque>
#include <initializer_list>
#include <map>
#include <mutex>
#include <set>

#include "gc_arm_drivers/can_bus.hpp"

namespace gc_arm
{

/// 실제 프로토콜 프레임으로 동작하는 가상 CAN 버스 + 모터 모델.
/// 하드웨어 없이 ArmDriver / ros2_control 전체 경로(프레임 생성·해석 포함)를 시험하기 위한 용도.
///
/// - AK(Servo): SetPos/SetPosSpd/SetRpm/SetCurrent(0=정지)/SetOrigin 처리,
///   feedback_rate_hz 주기로 0x29 피드백 송신. 속도 제한 내 등속 이동 (가속 무시)
/// - MKS: 0xF3 enable, 0xF5 절대위치, 0xF6 속도, 0x31 엔코더, 0x92 영점, 0xF7 정지 처리.
///   enable 상태에서만 이동
class SimulatedBus : public CanBus
{
public:
  /// @param deg_s_per_erpm  출력축 [deg/s] / ERPM  = 6 / (극쌍수 × 내장감속비)
  void addAk(uint8_t id, double deg_s_per_erpm, double initial_deg = 0.0);
  void addMks(uint16_t id, int64_t initial_counts = 0);

  bool send(const CanFrame & frame) override;
  bool receive(CanFrame & out, std::chrono::microseconds timeout) override;

  // ---- 시험용 장애 주입 / 조회 ----
  void setSilent(uint32_t id, bool silent);   ///< true면 해당 모터 응답/피드백 중단
  void setAkError(uint8_t id, uint8_t error);
  /// 모터 기준 위치 강제 설정 (전원 재투입 상황 재현 등)
  void setAkPosition(uint8_t id, double deg);
  double akPositionDeg(uint8_t id) const;
  int64_t mksCounts(uint16_t id) const;
  bool mksEnabled(uint16_t id) const;
  /// true면 0x31 응답 부호를 명령 좌표와 반대로 (실기 J4에서 관찰된 동작 재현)
  void setMksEncoderInverted(uint16_t id, bool inverted);
  /// true면 0xF6 속도 명령 방향을 반대로 (실기 J1: +rpm → 엔코더 감소)
  void setMksSpeedInverted(uint16_t id, bool inverted);
  double mksVelocityCps(uint16_t id) const;
  /// 외란/오버슈트 흉내: 실제 위치만 delta_counts 이동 (목표는 그대로)
  void nudgeMks(uint16_t id, double delta_counts);
  bool mksPositionMode(uint16_t id) const;  ///< 마지막 명령이 0xF5/0xF4(위치)인지
  void setMksStalled(uint16_t id, bool stalled);  ///< 구속 보호 발생 (정지, 0x3E = 1, 0x3D로 해제)
  void setMksIgnorePosition(uint16_t id, bool ignore);  ///< 0xF5 거부 + 현재 위치 유지 해제 (위치 유지 실패 재현)
  /// MKS 드라이버 리셋(전원 순단) 재현: 엔코더 0, enable 해제
  void resetMks(uint16_t id);
  /// AK가 명령 timeout으로 토크를 해제했는지 (실기: 명령 1 s 끊기면 해제)
  bool akReleased(uint8_t id) const;
  double ak_timeout_s{1.0};
  size_t sentFrames() const;

  double feedback_rate_hz{200.0};
  /// true면 AK 피드백 위치를 [0, 360)으로 되돌림 (실기 GUI 표시와 같은 동작 재현)
  void setAkWrapFeedback(bool wrap);

private:
  using Clock = std::chrono::steady_clock;

  struct Ak
  {
    double pos_deg{0}, target_deg{0}, vmax_deg_s{0}, vel_deg_s{0};
    double k{0};  // deg/s per erpm
    bool position_mode{false};
    double current{0};
    uint8_t error{0};
    Clock::time_point next_fb{};
    Clock::time_point last_cmd{};
    bool engaged{false}, released{false};
  };
  struct Mks
  {
    double counts{0}, target{0}, vmax_cps{0}, vel_cps{0};
    bool enabled{false}, position_mode{false}, encoder_inverted{false}, speed_inverted{false};
    bool stalled{false}, ignore_position{false};
  };

  void step(Clock::time_point now);
  void handle(const CanFrame & f);
  void pushMksReply(uint16_t id, std::initializer_list<uint8_t> data);

  mutable std::mutex mutex_;
  std::map<uint8_t, Ak> ak_;
  std::map<uint16_t, Mks> mks_;
  std::set<uint32_t> silent_;
  std::deque<CanFrame> rx_;
  Clock::time_point last_step_{Clock::now()};
  size_t sent_{0};
  bool ak_wrap_feedback_{false};
};

}  // namespace gc_arm
