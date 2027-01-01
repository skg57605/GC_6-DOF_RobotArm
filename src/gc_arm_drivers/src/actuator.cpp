#include "gc_arm_drivers/actuator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "gc_arm_drivers/ak_servo_protocol.hpp"
#include "gc_arm_drivers/joint_conversions.hpp"
#include "gc_arm_drivers/mks_protocol.hpp"

namespace gc_arm
{

// ------------------------------------------------------------------ Mock
MockActuator::MockActuator(JointConfig c)
: Actuator(std::move(c))
{
  state_.valid = true;
  state_.stamp = SteadyClock::now();
}

void MockActuator::commandFrames(double position, double velocity, std::vector<CanFrame> &)
{
  std::lock_guard<std::mutex> lk(mutex_);
  state_.position = conv::clampPosition(config_, position);
  state_.velocity = std::isnan(velocity) ? 0.0 : velocity;
  state_.stamp = SteadyClock::now();
}

void MockActuator::setPosition(double q)
{
  std::lock_guard<std::mutex> lk(mutex_);
  state_.position = q;
  state_.velocity = 0.0;
}

// ------------------------------------------------------------------ AK Servo
// ------------------------------------------------------------------ 속도 루프 (공통)
double VelocityLoop::update(
  const JointConfig & c, double target, double q, double v_ff, SteadyClock::time_point now)
{
  const double err = target - q;
  double v = v_ff + c.velocity_kp * err;
  if (v_ff == 0.0 && std::fabs(err) < c.velocity_deadband) {
    v = 0.0;
  }
  v = std::clamp(v, -c.max_velocity, c.max_velocity);
  // 가속 제한 (주기 간격이 길면 50 ms로 간주: 재시작 직후 급가속 방지)
  double dt = 0.05;
  if (last_time_) {
    dt = std::clamp(std::chrono::duration<double>(now - *last_time_).count(), 0.0, 0.05);
  }
  const double dv = c.velocity_accel * dt;
  v = std::clamp(v, last_v_ - dv, last_v_ + dv);
  last_v_ = v;
  last_time_ = now;
  return v;
}

// ------------------------------------------------------------------ AK Servo
void AkServoActuator::velocityCommand(double target, double v_ff, std::vector<CanFrame> & out)
{
  const double v = vloop_.update(config_, target, state_.position, v_ff, SteadyClock::now());
  hold_target_ = target;
  const double erpm = conv::akRadSToErpm(config_, conv::jointVelToActuator(config_, v));
  out.push_back(ak::servo::makeRpm(static_cast<uint8_t>(config_.can_id), erpm));
}

void AkServoActuator::commandFrames(double position, double velocity, std::vector<CanFrame> & out)
{
  if (config_.control == ControlMode::Velocity) {
    std::lock_guard<std::mutex> lk(mutex_);
    if (!state_.valid) {return;}
    velocityCommand(conv::clampPosition(config_, position), std::isnan(velocity) ? 0.0 : velocity, out);
    return;
  }
  const double q = conv::leadPosition(config_, position, velocity);
  double turn_offset = 0.0;
  double measured = 0.0;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    turn_offset = turn_offset_deg_;
    measured = state_.position;
  }
  // 관절 환산 액추에이터 각도 → 모터 기준 각도
  const double act_deg = conv::rad2deg(conv::jointToActuator(config_, q)) - turn_offset;
  const double speed_joint = conv::jointSpeedLimit(config_, velocity, q - measured);
  const double speed_erpm = conv::akRadSToErpm(config_, speed_joint * config_.ratio);
  const CanFrame f = ak::servo::makePositionSpeed(
    static_cast<uint8_t>(config_.can_id), act_deg, speed_erpm, config_.ak_accel_erpm_s2);
  out.push_back(f);
  std::lock_guard<std::mutex> lk(mutex_);
  last_command_ = f;
}

void AkServoActuator::deactivateFrames(std::vector<CanFrame> & out)
{
  if (config_.control != ControlMode::Velocity) {
    return;  // 위치 모드: 유지 스레드가 마지막 명령을 재송신
  }
  std::lock_guard<std::mutex> lk(mutex_);
  vloop_.stopped();
  out.push_back(ak::servo::makeRpm(static_cast<uint8_t>(config_.can_id), 0.0));
  if (state_.valid) {hold_target_ = state_.position;}  // 그 자리에서 유지
}

void AkServoActuator::holdFrames(std::vector<CanFrame> & out)
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (config_.control == ControlMode::Velocity) {
    if (!state_.valid) {return;}
    if (!hold_target_) {hold_target_ = state_.position;}
    const double age = std::chrono::duration<double>(SteadyClock::now() - state_.stamp).count();
    if (age > 5 * config_.feedback_timeout) {
      // 피드백이 끊기면 위치 루프를 돌릴 수 없음 → 속도 0 (모터 속도 루프가 정지 유지)
      vloop_.stopped();
      out.push_back(ak::servo::makeRpm(static_cast<uint8_t>(config_.can_id), 0.0));
      return;
    }
    velocityCommand(*hold_target_, 0.0, out);
    return;
  }
  if (last_command_) {
    out.push_back(*last_command_);
    return;
  }
  if (!have_raw_) {
    return;
  }
  const double speed_erpm = conv::akRadSToErpm(config_, conv::jointSpeedLimit(config_, 0.0) * config_.ratio);
  out.push_back(ak::servo::makePositionSpeed(
      static_cast<uint8_t>(config_.can_id), unwrapped_deg_, speed_erpm, config_.ak_accel_erpm_s2));
}

bool AkServoActuator::handleFrame(const CanFrame & frame, SteadyClock::time_point now)
{
  auto fb = ak::servo::parseFeedback(frame);
  if (!fb || fb->driver_id != config_.can_id) {
    return false;
  }
  std::lock_guard<std::mutex> lk(mutex_);
  if (!have_raw_) {
    unwrapped_deg_ = fb->position_deg;
    have_raw_ = true;
  } else {
    double d = fb->position_deg - last_raw_deg_;
    if (std::fabs(d) > 180.0) {
      // 값이 한 번에 180° 넘게 바뀜 = 360° 되돌림 (Multi-turn에서는 발생하지 않음)
      // 속도 제어는 모터 위치 루프를 쓰지 않으므로 되돌림이 정상
      if (config_.ak_require_multi_turn && config_.control == ControlMode::Position) {single_turn_detected_ = true;}
    }
    if (d > 180.0) {d -= 360.0;}
    if (d < -180.0) {d += 360.0;}
    unwrapped_deg_ += d;
  }
  last_raw_deg_ = fb->position_deg;
  state_.position = conv::actuatorToJoint(config_, conv::deg2rad(unwrapped_deg_ + turn_offset_deg_));
  state_.velocity = conv::actuatorVelToJoint(config_, conv::akErpmToRadS(config_, fb->speed_erpm));
  state_.current = fb->current_a;
  state_.effort = config_.direction * fb->current_a * config_.ak_torque_constant * config_.ratio;
  state_.temperature = fb->temperature_c;
  state_.error = fb->error != 0 ? fb->error : (single_turn_detected_ ? kSingleTurnError : 0);
  state_.valid = true;
  state_.stamp = now;
  return true;
}

std::string AkServoActuator::resolveStartup()
{
  if (!config_.startup_reference) {
    return {};
  }
  std::lock_guard<std::mutex> lk(mutex_);
  // 관절 기준 자세에 해당하는 액추에이터 각도와 현재 모터 각도의 차이를 360° 단위로 반올림
  const double ref_act_deg = conv::rad2deg(conv::jointToActuator(config_, *config_.startup_reference));
  const double k = std::round((ref_act_deg - unwrapped_deg_) / 360.0);
  turn_offset_deg_ = 360.0 * k;
  state_.position = conv::actuatorToJoint(config_, conv::deg2rad(unwrapped_deg_ + turn_offset_deg_));
  const double window = startupWindow();
  char buf[320];
  if (window > 0.0) {
    std::snprintf(buf, sizeof(buf), "%s: 모터 %.1f deg, 회전 보정 %+.0f deg → 관절 %.2f deg (기준 %.1f deg, 허용 ±%.1f deg)",
      config_.name.c_str(), unwrapped_deg_, turn_offset_deg_, conv::rad2deg(state_.position),
      conv::rad2deg(*config_.startup_reference), conv::rad2deg(window));
  } else {
    std::snprintf(buf, sizeof(buf), "%s: 모터 %.1f deg, 회전 보정 %+.0f deg → 관절 %.2f deg (기준 %.1f deg) "
      "[경고: 가동범위가 회전수 후보 간격보다 넓어 잘못된 시작 자세를 감지할 수 없음 → RViz와 실제 자세 대조]",
      config_.name.c_str(), unwrapped_deg_, turn_offset_deg_, conv::rad2deg(state_.position),
      conv::rad2deg(*config_.startup_reference));
  }
  return buf;
}

double AkServoActuator::startupWindow() const
{
  // 관절 기준 회전수 후보 간격 = 360°/ratio → 후보 사이 중간점까지 = π/ratio
  const double half = conv::kPi / std::fabs(config_.ratio);
  double window = kStartupWindowFraction * half;
  if (config_.startup_reference && std::isfinite(config_.min_position) && std::isfinite(config_.max_position)) {
    // 실제 자세 d(기준 대비)가 |d| > half 이면 2·half - |d| 로 보임 → 가동범위 최대 |d|로도 창 밖에 보이게
    const double ref = *config_.startup_reference;
    const double max_dist =
      std::max(std::fabs(config_.min_position - ref), std::fabs(config_.max_position - ref)) + kStartupLimitMargin;
    if (max_dist > half) {window = std::min(window, 2.0 * half - max_dist);}
  }
  return std::max(window, 0.0);
}

std::string AkServoActuator::startupError() const
{
  if (!config_.startup_reference) {return {};}
  const double window = startupWindow();
  if (window <= 0.0) {return {};}  // 판별 불가 구성: resolveStartup 로그에 경고
  std::lock_guard<std::mutex> lk(mutex_);
  const double dist = state_.position - *config_.startup_reference;
  if (std::fabs(dist) <= window) {return {};}
  char buf[320];
  std::snprintf(buf, sizeof(buf),
    "%s: 시작 각도 %.1f deg가 기준 %.1f deg에서 %+.1f deg 벗어남 (허용 ±%.1f deg) → 실제 회전수를 확신할 수 없음. "
    "팔을 시작 자세 근처로 옮긴 뒤 재기동 (토크 해제 상태에서 손으로)",
    config_.name.c_str(), conv::rad2deg(state_.position), conv::rad2deg(*config_.startup_reference),
    conv::rad2deg(dist), conv::rad2deg(window));
  return buf;
}

double AkServoActuator::motorAngleDeg() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return unwrapped_deg_;
}

double AkServoActuator::turnOffsetDeg() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return turn_offset_deg_;
}

// ------------------------------------------------------------------ MKS
void MksActuator::activateFrames(std::vector<CanFrame> & out)
{
  out.push_back(mks::makeEnable(config_.can_id, true));
  std::lock_guard<std::mutex> lk(mutex_);
  last_sent_axis_.reset();  // 활성화 후 첫 명령은 반드시 송신
  last_rpm_.reset();
  pos_hold_ = false;
  hold_armed_ = false;
  hold_axis_.reset();
  hold_cmd_.reset();
}

void MksActuator::speedFrame(double v_joint, bool force, std::vector<CanFrame> & out)
{
  const double rpm_act = conv::radSToRpm(conv::jointVelToActuator(config_, v_joint));
  const double raw = config_.mks_speed_sign * config_.mks_encoder_sign * rpm_act;
  long r = std::lround(raw);  // 0.5 rpm 미만은 0 (목표 근처는 0xF5 위치 유지가 담당)
  r = std::clamp(r, -static_cast<long>(config_.mks_max_rpm), static_cast<long>(config_.mks_max_rpm));
  const int rpm = static_cast<int>(r);
  const auto now = SteadyClock::now();
  if (!force && last_rpm_ && *last_rpm_ == rpm && now - last_rpm_time_ < kSpeedResendPeriod) {
    return;
  }
  out.push_back(mks::makeSpeed(config_.can_id, rpm, config_.mks_acc));
  last_rpm_ = rpm;
  last_rpm_time_ = now;
}

void MksActuator::holdStep(double target, bool restart, std::vector<CanFrame> & out)
{
  const auto now = SteadyClock::now();
  if (restart || !pos_hold_) {
    // 1단계: 속도 0으로 정지 (0xF6 회전 중에는 0xF5가 무시되므로 먼저 속도 모드를 멈춤)
    out.push_back(mks::makeSpeed(config_.can_id, 0, config_.mks_acc));
    pos_hold_ = true;
    hold_armed_ = false;
    hold_cmd_ = target;
    stop_time_ = now;
    vloop_.stopped();
    last_rpm_.reset();  // 다음 0xF6은 반드시 송신
    return;
  }
  if (!hold_armed_ && now - stop_time_ < kStopSettle) {
    return;
  }
  // 안전망: 유지 중인데 오차가 계속 커지면(0xF5가 무시됨 등) 다시 정지부터
  const double settle = std::max(
    config_.velocity_deadband, conv::kPi / 30.0 / config_.ratio / config_.velocity_kp);
  if (hold_armed_ && state_.valid && std::fabs(*hold_cmd_ - state_.position) > 4.0 * settle &&
    now - hold_axis_time_ > kStopSettle * 4 && state_.error != kHoldFailError)
  {
    // 짧은 시간에 재유지가 반복되면 = 모터가 위치를 잡지 못함 → 오류로 알림 (이후에는 0xF5 유지만 계속)
    if (hold_restarts_ == 0 || now - hold_restart_window_ > kHoldFailWindow) {
      hold_restarts_ = 0;
      hold_restart_window_ = now;
    }
    if (++hold_restarts_ >= kMaxHoldRestarts && state_.error == 0) {
      state_.error = kHoldFailError;
    }
    holdStep(*hold_cmd_, true, out);
    return;
  }
  const int32_t axis = static_cast<int32_t>(
    std::lround(conv::mksRadToCounts(conv::jointToActuator(config_, conv::clampPosition(config_, *hold_cmd_)))));
  if (hold_armed_ && hold_axis_ && *hold_axis_ == axis && now - hold_axis_time_ < kResendPeriod) {
    return;
  }
  // 2단계: 0xF5 위치 유지 (MKS 자체 위치 루프 — 통신이 끊겨도 유지)
  out.push_back(mks::makePosAbsAxis(
      config_.can_id, std::min<uint16_t>(kSettleRpm, config_.mks_max_rpm), config_.mks_acc, axis));
  hold_armed_ = true;
  hold_axis_ = axis;
  hold_axis_time_ = now;
}

void MksActuator::deactivateFrames(std::vector<CanFrame> & out)
{
  if (config_.control != ControlMode::Velocity) {
    return;  // 위치 모드: MKS가 마지막 목표를 유지
  }
  std::lock_guard<std::mutex> lk(mutex_);
  if (!state_.valid) {
    speedFrame(0.0, true, out);
    return;
  }
  // 남은 목표로 계속 가지 않고 그 자리에서 MKS 위치 루프로 정지·유지 (통신이 끊겨도 유지됨)
  hold_target_ = state_.position;
  holdStep(state_.position, true, out);
}

void MksActuator::holdFrames(std::vector<CanFrame> & out)
{
  if (config_.control != ControlMode::Velocity) {
    return;
  }
  out.push_back(mks::makeReadEncoderAddition(config_.can_id));  // 유지 중에도 위치 갱신 (상태 표시용)
  std::lock_guard<std::mutex> lk(mutex_);
  if (state_.valid) {
    holdStep(pos_hold_ && hold_cmd_ ? *hold_cmd_ : hold_target_.value_or(state_.position), false, out);
  }
}

void MksActuator::pollFrames(std::vector<CanFrame> & out)
{
  out.push_back(mks::makeReadEncoderAddition(config_.can_id));
  std::lock_guard<std::mutex> lk(mutex_);
  if (++poll_count_ >= kProtectionPollEvery) {
    poll_count_ = 0;
    out.push_back(mks::makeReadProtection(config_.can_id));
  }
}

void MksActuator::commandFrames(double position, double velocity, std::vector<CanFrame> & out)
{
  if (config_.control == ControlMode::Velocity) {
    std::lock_guard<std::mutex> lk(mutex_);
    if (!state_.valid) {return;}
    const double target = conv::clampPosition(config_, position);
    const double v_ff = std::isnan(velocity) ? 0.0 : velocity;
    hold_target_ = target;
    const double err = target - state_.position;
    // 1 rpm에 해당하는 관절 위치 오차 (kp 기준): 이보다 작으면 0xF6으로는 미세 제어 불가
    const double settle = std::max(
      config_.velocity_deadband, conv::kPi / 30.0 / config_.ratio / config_.velocity_kp);
    const bool cmd_still = std::fabs(v_ff) < 1e-4;  // [rad/s] 궤적이 멈춤 (스플라인 잔여값 허용)
    bool want_hold;
    if (pos_hold_ && hold_cmd_) {
      // 유지 중: 명령 목표가 그대로면 계속 유지. 위치 오차는 MKS 자체 위치 루프(0xF5)가 처리하므로
      // 오차로는 빠져나오지 않음 (오버슈트·진동 때 0xF6 ↔ 0xF5를 오가며 헌팅하던 문제 방지)
      want_hold = cmd_still && std::fabs(target - *hold_cmd_) < settle;
    } else {
      want_hold = cmd_still && std::fabs(err) < settle;
    }
    if (want_hold) {
      holdStep(pos_hold_ && hold_cmd_ ? *hold_cmd_ : target, false, out);
      return;
    }
    pos_hold_ = false;
    hold_armed_ = false;
    speedFrame(vloop_.update(config_, target, state_.position, v_ff, SteadyClock::now()), false, out);
    return;
  }
  const double q = conv::leadPosition(config_, position, velocity);
  const double counts = conv::mksRadToCounts(conv::jointToActuator(config_, q));
  const double speed_joint = conv::jointSpeedLimit(config_, velocity, q - state().position);
  const double rpm = conv::radSToRpm(speed_joint * config_.ratio);
  const uint16_t rpm_cmd = static_cast<uint16_t>(
    std::clamp(std::lround(rpm), 1L, static_cast<long>(config_.mks_max_rpm)));
  const int32_t axis = static_cast<int32_t>(std::lround(counts));
  const auto now = SteadyClock::now();
  if (last_sent_axis_ && *last_sent_axis_ == axis && now - last_sent_time_ < kResendPeriod) {
    return;  // 목표 불변 → 재송신 생략
  }
  out.push_back(mks::makePosAbsAxis(config_.can_id, rpm_cmd, config_.mks_acc, axis));
  last_sent_axis_ = axis;
  last_sent_time_ = now;
}

bool MksActuator::handleFrame(const CanFrame & frame, SteadyClock::time_point now)
{
  if (frame.error || frame.extended || frame.id != config_.can_id) {
    return false;
  }
  if (auto prot = mks::parseStatus(frame, mks::Cmd::ReadProtection)) {
    if (*prot == 1) {
      std::lock_guard<std::mutex> lk(mutex_);
      if (state_.error == 0) {state_.error = kStallError;}
    }
    return true;
  }
  auto enc = mks::parseEncoderAddition(frame);
  if (!enc) {
    // 같은 ID의 다른 응답(F3/F5 상태 등)은 소비만 함
    return mks::checkCrc(frame);
  }
  // 엔코더 값을 명령 좌표로 변환 (부호 보정)
  const int64_t counts = config_.mks_encoder_sign * *enc;
  const double q = conv::actuatorToJoint(config_, conv::mksCountsToRad(counts));
  std::lock_guard<std::mutex> lk(mutex_);
  // 비정상 점프 감지: 모터가 물리적으로 낼 수 없는 속도로 값이 바뀌면 드라이버 리셋(전원 순단 등)으로 판단.
  // MKS는 전원 투입 시 엔코더가 0으로 초기화되므로, 리셋 후 값을 믿으면 엉뚱한 위치로 구동하게 됨.
  if (last_stamp_ && have_counts_) {
    const double dt = std::max(std::chrono::duration<double>(now - *last_stamp_).count(), 0.01);
    // 드라이버는 mks_max_rpm 이하로만 명령 → 1.5배 + 여유를 넘는 변화는 물리적으로 불가능
    const double max_counts = 1.5 * config_.mks_max_rpm * mks::kCountsPerRev / 60.0 * dt + 300.0;
    if (std::fabs(static_cast<double>(counts - last_counts_)) > max_counts) {
      state_.error = kEncoderJumpError;
    }
  }
  last_counts_ = counts;
  have_counts_ = true;
  if (last_stamp_) {
    const double dt = std::chrono::duration<double>(now - *last_stamp_).count();
    if (dt > 1e-4) {
      const double v_raw = (q - last_position_) / dt;
      const double a = config_.velocity_filter;
      state_.velocity = a * v_raw + (1.0 - a) * state_.velocity;
    }
  }
  last_stamp_ = now;
  last_position_ = q;
  state_.position = q;
  state_.valid = true;
  state_.stamp = now;
  return true;
}

std::unique_ptr<Actuator> makeActuator(const JointConfig & config)
{
  switch (config.type) {
    case ActuatorType::AkServo: return std::make_unique<AkServoActuator>(config);
    case ActuatorType::Mks: return std::make_unique<MksActuator>(config);
    case ActuatorType::Mock: break;
  }
  return std::make_unique<MockActuator>(config);
}

}  // namespace gc_arm
