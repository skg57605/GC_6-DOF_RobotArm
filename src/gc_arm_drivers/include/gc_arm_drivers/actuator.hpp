#pragma once

#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "gc_arm_drivers/can_frame.hpp"
#include "gc_arm_drivers/joint_config.hpp"

namespace gc_arm
{

using SteadyClock = std::chrono::steady_clock;

/// 관절 좌표계 상태
struct ActuatorState
{
  double position{0.0};     ///< [rad]
  double velocity{0.0};     ///< [rad/s]
  double effort{0.0};       ///< [Nm] (AK: kt 설정 시)
  /// [A] AK만 보고. 보고하지 않는 액추에이터(MKS, mock)는 NaN = 값 없음
  double current{std::numeric_limits<double>::quiet_NaN()};
  /// [°C] AK만 보고. 보고하지 않는 액추에이터(MKS, mock)는 NaN = 값 없음
  double temperature{std::numeric_limits<double>::quiet_NaN()};
  uint8_t error{0};         ///< 드라이버 에러 코드 (AK)
  bool valid{false};        ///< 피드백을 한 번이라도 받았는지
  SteadyClock::time_point stamp{};  ///< 마지막 피드백 수신 시각
};

/// 속도 명령 + 위치 루프 (AK·MKS 공통, ControlMode::Velocity). 호출자가 동기화.
///   v = v_ff + kp × (target - q),  v_ff 없이 |오차| < deadband면 0,  |v| ≤ max_velocity,  |Δv| ≤ accel × dt
class VelocityLoop
{
public:
  /// @return 관절 속도 명령 [rad/s]
  double update(const JointConfig & c, double target, double q, double v_ff, SteadyClock::time_point now);
  /// 속도 0으로 정지했음을 반영 (다음 명령은 0부터 가속)
  void stopped() {last_v_ = 0.0;}

private:
  double last_v_{0.0};
  std::optional<SteadyClock::time_point> last_time_;
};

/// 관절 하나를 구동하는 액추에이터. 프로토콜 프레임 생성/해석과 단위 변환을 담당.
/// - 명령/폴링 프레임 생성: 제어 스레드
/// - handleFrame(): 수신 스레드
/// 상태는 내부 뮤텍스로 보호된다.
class Actuator
{
public:
  explicit Actuator(JointConfig config) : config_(std::move(config)) {}
  virtual ~Actuator() = default;

  const JointConfig & config() const {return config_;}
  virtual bool usesBus() const {return true;}

  /// 활성화 시 보낼 프레임 (예: MKS enable)
  virtual void activateFrames(std::vector<CanFrame> & /*out*/) {}
  /// 첫 피드백 수신 후, 활성화 직전에 호출 (예: AK 회전수 결정). 설명 문자열 반환(로그용)
  virtual std::string resolveStartup() {return {};}
  /// resolveStartup() 뒤 호출: 비어 있지 않으면 기동 거부 사유 (회전수 판별을 믿을 수 없는 시작 자세)
  virtual std::string startupError() const {return {};}
  /// 비활성화 시 보낼 프레임
  virtual void deactivateFrames(std::vector<CanFrame> & /*out*/) {}
  /// 비활성/오류 상태에서 주기적으로 보낼 위치 유지 프레임
  /// (AK는 명령이 timeout(1 s) 동안 끊기면 토크를 해제하므로 필요)
  virtual void holdFrames(std::vector<CanFrame> & /*out*/) {}
  /// 매 주기 상태 조회 요청 (예: MKS 0x31)
  virtual void pollFrames(std::vector<CanFrame> & /*out*/) {}
  /// 매 주기 명령. position [rad], velocity [rad/s] (NaN = 속도 명령 없음)
  virtual void commandFrames(double position, double velocity, std::vector<CanFrame> & out) = 0;
  /// 수신 프레임 처리. 이 액추에이터의 프레임이면 true
  virtual bool handleFrame(const CanFrame & frame, SteadyClock::time_point now) = 0;

  ActuatorState state() const
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return state_;
  }

protected:
  JointConfig config_;
  mutable std::mutex mutex_;
  ActuatorState state_;
};

/// 하드웨어 없는 관절: 명령을 그대로 상태로 반영 (mock_components와 동일한 동작)
class MockActuator : public Actuator
{
public:
  explicit MockActuator(JointConfig c);
  bool usesBus() const override {return false;}
  void commandFrames(double position, double velocity, std::vector<CanFrame> & out) override;
  bool handleFrame(const CanFrame &, SteadyClock::time_point) override {return false;}
  /// 초기 위치 설정
  void setPosition(double q);
};

/// CubeMars AK, Servo 모드. 명령 = 위치-속도 루프(mode 6), 상태 = 주기 피드백(0x29)
///
/// 위치 처리:
///  - 피드백 각도를 연속값으로 이어 붙임(unwrap): 한 번에 180° 넘게 바뀌면 360° 경계 통과로 판단.
///    (피드백이 0~360°로 되돌아가거나 int16 범위를 넘는 경우 모두 대응)
///  - resolveStartup(): startup_reference에 가장 가까운 회전수를 골라 turn_offset(360° 배수)을 정함.
///    명령은 다시 모터 기준 각도(= 관절 환산 각도 - turn_offset)로 보낸다.
///
/// control = Velocity: 매 주기 속도 명령(mode 3) = v_cmd + kp × (목표 - 현재), 속도·가속 제한.
///  모터 위치 루프를 쓰지 않으므로 Single/Multi 설정과 무관. 유지 스레드도 같은 법칙으로 마지막 목표를 유지.
class AkServoActuator : public Actuator
{
public:
  explicit AkServoActuator(JointConfig c) : Actuator(std::move(c)) {}
  void commandFrames(double position, double velocity, std::vector<CanFrame> & out) override;
  bool handleFrame(const CanFrame & frame, SteadyClock::time_point now) override;
  std::string resolveStartup() override;
  /// Velocity: 속도 0 + 현재 위치를 유지 목표로
  void deactivateFrames(std::vector<CanFrame> & out) override;
  /// 마지막으로 보낸 명령을 다시 보냄 (명령이 없었으면 현재 위치 유지 명령)
  void holdFrames(std::vector<CanFrame> & out) override;

  /// 피드백 360° 되돌림 감지(Single-turn 모드) 에러 코드. 한 번 발생하면 재구성 전까지 유지
  static constexpr uint8_t kSingleTurnError = 0xE2;

  std::string startupError() const override;
  /// 시작 자세 허용 범위 [rad] (startup_reference 기준 ±). 회전수 후보 간격(360°/ratio)의 절반보다 좁게,
  /// 그리고 가동범위 안 어떤 잘못된 자세도 이 범위 밖으로 보이도록 정함. 0 = 판별 불가(검사 생략)
  double startupWindow() const;
  /// 허용 범위를 후보 간격 절반의 이 비율 이하로 (경계 근처 = 잡음에도 회전수가 바뀔 수 있음)
  static constexpr double kStartupWindowFraction = 0.75;
  /// 가동범위에 더하는 여유 [rad] (한계를 약간 넘은 자세도 판별)
  static constexpr double kStartupLimitMargin = 0.0873;

  /// 시험/로그용: 모터 기준 연속 각도 [deg], 선택된 회전 보정 [deg]
  double motorAngleDeg() const;
  double turnOffsetDeg() const;

private:
  bool have_raw_{false};
  double last_raw_deg_{0.0};
  double unwrapped_deg_{0.0};   // 모터 기준 연속 각도
  double turn_offset_deg_{0.0}; // 360° 배수
  std::optional<CanFrame> last_command_;
  bool single_turn_detected_{false};

  // Velocity 제어
  void velocityCommand(double target, double v_ff, std::vector<CanFrame> & out);  // mutex_ 잡은 상태로 호출
  std::optional<double> hold_target_;      // 관절 [rad]
  VelocityLoop vloop_;
};

/// MKS SERVO42D/57D. 명령 = 0xF5 절대위치(축 좌표), 상태 = 0x31 폴링 + 위치 미분 속도
///
/// control = Velocity: 0xF6 속도 명령 + 위치 루프(VelocityLoop). 0xF5를 매 주기 보내면 MKS가 명령마다
///  가감속·정지를 반복해 "가다 서다" 끊김이 생김(실기) → 속도만 연속으로 바꿔 부드럽게 구동.
///  rpm 부호 = mks_speed_sign × mks_encoder_sign × (명령 좌표 속도).
///  0xF6 해상도는 1 rpm(직결 J1이면 관절 6°/s)이라 목표 근처에서 속도 루프를 계속 돌리면 ±1 rpm 펄스로
///  움찔거림(실기 J1) → 속도 명령이 없고 오차가 "1 rpm 상당 오차"(모터축 약 0.75°) 이내면 0xF5 절대위치로
///  넘겨 MKS 자체 위치 루프로 정지·유지. 다시 움직일 때(속도 명령 ≠ 0 또는 오차 2배 초과) 0xF6으로 복귀.
///  비활성화/정리 시에도 현재 위치 0xF5 → 정지 상태에서 통신이 끊겨도 그 자리 유지.
///  ⚠ 움직이는 중 프로세스 강제 종료·USB 단선 시에는 마지막 속도로 계속 돌 수 있음 (하드웨어 E-stop 필수)
///
/// MKS는 명령이 끊겨도 마지막 목표를 유지하므로, 목표(축 좌표)가 바뀌지 않으면 0xF5를 다시
/// 보내지 않는다(버스 트래픽·상태 응답 감소). 혹시 모를 프레임 손실에 대비해 kResendPeriod마다 재송신.
class MksActuator : public Actuator
{
public:
  explicit MksActuator(JointConfig c) : Actuator(std::move(c)) {}
  void activateFrames(std::vector<CanFrame> & out) override;
  void deactivateFrames(std::vector<CanFrame> & out) override;
  void holdFrames(std::vector<CanFrame> & out) override;
  void pollFrames(std::vector<CanFrame> & out) override;
  void commandFrames(double position, double velocity, std::vector<CanFrame> & out) override;
  bool handleFrame(const CanFrame & frame, SteadyClock::time_point now) override;

  static constexpr std::chrono::milliseconds kResendPeriod{500};
  /// 속도 명령이 바뀌지 않아도 재송신하는 주기 (프레임 손실 대비)
  static constexpr std::chrono::milliseconds kSpeedResendPeriod{200};
  /// 속도→위치 유지 전환 시 0xF5 속도 [rpm] (남은 오차는 모터축 1° 미만)
  static constexpr uint16_t kSettleRpm{10};
  /// 엔코더 비정상 점프(드라이버 리셋 의심) 에러 코드. 한 번 발생하면 재구성 전까지 유지
  static constexpr uint8_t kEncoderJumpError = 0xE1;
  /// MKS 구속(stall) 보호 발생: 드라이버가 출력을 끊고 명령을 무시 (0x3E 조회). release-stall 필요
  static constexpr uint8_t kStallError = 0xE3;
  /// 위치 유지 실패: 유지 중 오차가 커져 정지→재유지를 짧은 시간에 반복 (외력·걸림·탈조)
  static constexpr uint8_t kHoldFailError = 0xE4;
  /// 구속 보호 조회 주기 (pollFrames 호출 N번마다 1번, 100 Hz 기준 약 5 Hz)
  static constexpr int kProtectionPollEvery = 20;
  /// kHoldFailWindow 안에 재유지가 이 횟수에 이르면 kHoldFailError
  static constexpr int kMaxHoldRestarts = 5;
  static constexpr std::chrono::seconds kHoldFailWindow{5};

private:
  std::optional<SteadyClock::time_point> last_stamp_;
  double last_position_{0.0};
  std::optional<int32_t> last_sent_axis_;
  SteadyClock::time_point last_sent_time_{};
  int64_t last_counts_{0};
  bool have_counts_{false};

  // Velocity 제어 (mutex_ 잡은 상태로 호출)
  void speedFrame(double v_joint, bool force, std::vector<CanFrame> & out);
  /// 정지·유지 단계: 진입 시 0xF6 속도 0으로 먼저 정지 → kStopSettle 후 0xF5 위치 유지.
  /// (실기: 0xF6 회전 중에는 0xF5가 무시됨 → 바로 0xF5만 보내면 마지막 속도로 계속 회전)
  void holdStep(double target, bool restart, std::vector<CanFrame> & out);
  static constexpr std::chrono::milliseconds kStopSettle{50};
  bool hold_armed_{false};        // 0xF5 송신 완료
  int hold_restarts_{0};          // kHoldFailWindow 안의 안전망 재유지 횟수
  SteadyClock::time_point hold_restart_window_{};
  int poll_count_{0};
  SteadyClock::time_point stop_time_{};
  bool pos_hold_{false};          // 0xF5로 정지·유지 중
  std::optional<int32_t> hold_axis_;
  std::optional<double> hold_cmd_;  // 0xF5 유지에 들어갈 때의 관절 목표 (유지 중에는 고정)
  SteadyClock::time_point hold_axis_time_{};
  VelocityLoop vloop_;
  std::optional<double> hold_target_;
  std::optional<int> last_rpm_;
  SteadyClock::time_point last_rpm_time_{};
};

std::unique_ptr<Actuator> makeActuator(const JointConfig & config);

}  // namespace gc_arm
