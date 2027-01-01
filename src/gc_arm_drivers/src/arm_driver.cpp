#include "gc_arm_drivers/arm_driver.hpp"

#include <linux/can/error.h>

#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <thread>

#include "gc_arm_drivers/joint_conversions.hpp"
#include "gc_arm_drivers/simulated_bus.hpp"

namespace gc_arm
{

namespace
{

void setError(std::string * error, const std::string & msg)
{
  if (error) {*error = msg;}
}

}  // namespace

ArmDriver::ArmDriver() = default;

ArmDriver::~ArmDriver()
{
  cleanup();
}

bool ArmDriver::anyBusJoint() const
{
  for (const auto & a : actuators_) {
    if (a->usesBus()) {return true;}
  }
  return false;
}

bool ArmDriver::configure(const Options & options, const std::vector<JointConfig> & joints, std::string * error)
{
  cleanup();

  // ID 중복 검사 (AK 확장 프레임과 MKS 표준 프레임은 ID 공간이 다름)
  std::set<uint16_t> ak_ids, mks_ids;
  for (const auto & j : joints) {
    auto & ids = j.type == ActuatorType::AkServo ? ak_ids : mks_ids;
    if (j.type != ActuatorType::Mock && !ids.insert(j.can_id).second) {
      setError(error, j.name + ": CAN ID " + std::to_string(j.can_id) + " 중복");
      return false;
    }
    actuators_.push_back(makeActuator(j));
  }

  if (!anyBusJoint()) {
    return true;  // 전부 mock → 버스 불필요
  }

  if (options.can_interface == "sim") {
    auto sim = std::make_unique<SimulatedBus>();
    for (const auto & j : joints) {
      if (j.type == ActuatorType::AkServo) {
        sim->addAk(static_cast<uint8_t>(j.can_id), 6.0 / (j.ak_pole_pairs * j.ak_internal_ratio));
      } else if (j.type == ActuatorType::Mks) {
        sim->addMks(j.can_id);
      }
    }
    sim_bus_ = sim.get();
    bus_ = std::move(sim);
  } else {
    auto sock = std::make_unique<SocketCanBus>();
    std::string err;
    if (!sock->open(options.can_interface, &err)) {
      setError(error, options.can_interface + " 열기 실패: " + err);
      actuators_.clear();
      return false;
    }
    bus_ = std::move(sock);
  }

  running_ = true;
  rx_thread_ = std::thread(&ArmDriver::rxLoop, this);
  activate_timeout_ = options.activate_timeout;
  return true;
}

void ArmDriver::rxLoop()
{
  CanFrame f;
  while (running_) {
    if (!bus_->receive(f, std::chrono::milliseconds(10))) {
      continue;
    }
    const auto now = SteadyClock::now();
    if (f.error) {
      ++error_frames_;
      if (f.id & CAN_ERR_BUSOFF) {bus_off_ = true;}
      continue;
    }
    bool handled = false;
    for (auto & a : actuators_) {
      if (a->usesBus() && a->handleFrame(f, now)) {
        handled = true;
        break;
      }
    }
    if (!handled) {++unknown_frames_;}
  }
}

bool ArmDriver::sendAll(const std::vector<CanFrame> & frames, std::string * error)
{
  for (const auto & f : frames) {
    if (!bus_->send(f)) {
      setError(error, "CAN 송신 실패 " + toString(f) + ": " + bus_->lastError());
      return false;
    }
  }
  return true;
}

bool ArmDriver::activate(std::string * error)
{
  stopHold();
  if (!anyBusJoint()) {
    active_ = true;
    return true;
  }
  bus_off_ = false;

  scratch_.clear();
  for (auto & a : actuators_) {a->activateFrames(scratch_);}
  if (!sendAll(scratch_, error)) {return false;}

  // 모든 버스 관절의 첫 피드백 대기 (MKS는 폴링 필요)
  const auto deadline = SteadyClock::now() + activate_timeout_;
  while (SteadyClock::now() < deadline) {
    bool all_valid = true;
    scratch_.clear();
    for (auto & a : actuators_) {
      if (a->usesBus() && !a->state().valid) {
        all_valid = false;
        a->pollFrames(scratch_);
      }
    }
    if (all_valid) {
      startup_log_.clear();
      for (auto & a : actuators_) {
        if (auto msg = a->resolveStartup(); !msg.empty()) {startup_log_.push_back(msg);}
      }
      // AK 회전수 판별을 믿을 수 없는 시작 자세 → 기동 거부 (엉뚱한 좌표로 조용히 시작하는 것 방지)
      std::string window_errors;
      for (auto & a : actuators_) {
        if (auto e = a->startupError(); !e.empty()) {window_errors += e + "; ";}
      }
      if (!window_errors.empty()) {
        setError(error, "시작 자세 확인 실패: " + window_errors);
        return false;
      }
      // 가동범위 밖에서 시작하면 첫 명령이 범위 끝으로 클램프되어 큰 이동이 발생 → 기동 거부
      std::ostringstream bad;
      for (auto & a : actuators_) {
        if (!a->usesBus()) {continue;}
        const auto & c = a->config();
        const double q = a->state().position;
        if (q < c.min_position - kActivateRangeMargin || q > c.max_position + kActivateRangeMargin) {
          bad << c.name << "=" << q * 180.0 / M_PI << "deg(범위 " << c.min_position * 180.0 / M_PI
              << "~" << c.max_position * 180.0 / M_PI << ") ";
        }
      }
      if (!bad.str().empty()) {
        setError(error, "가동범위 밖에서 시작: " + bad.str() +
          "→ 영점(offset)·시작 자세·모터 좌표 확인 (MKS는 전원 재투입 또는 zero 필요할 수 있음)");
        return false;
      }
      active_ = true;
      return true;
    }
    if (!sendAll(scratch_, error)) {return false;}
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  std::ostringstream os;
  os << "피드백 없음:";
  for (auto & a : actuators_) {
    if (a->usesBus() && !a->state().valid) {
      os << ' ' << a->config().name << "(" << toString(a->config().type) << " id=" << a->config().can_id << ")";
    }
  }
  setError(error, os.str());
  return false;
}

void ArmDriver::deactivate()
{
  if (bus_ && active_) {
    scratch_.clear();
    for (auto & a : actuators_) {a->deactivateFrames(scratch_);}
    sendAll(scratch_, nullptr);
    active_ = false;
    startHold();  // 제어하던 관절만 계속 유지 (한 번도 활성화하지 않은 모터는 건드리지 않음)
    return;
  }
  active_ = false;
}

void ArmDriver::startHold()
{
  if (!bus_ || holding_) {
    return;
  }
  holding_ = true;
  hold_thread_ = std::thread(&ArmDriver::holdLoop, this);
}

void ArmDriver::stopHold()
{
  holding_ = false;
  if (hold_thread_.joinable()) {
    hold_thread_.join();
  }
}

void ArmDriver::holdLoop()
{
  std::vector<CanFrame> frames;
  auto next = SteadyClock::now();
  while (holding_) {
    frames.clear();
    for (auto & a : actuators_) {a->holdFrames(frames);}
    for (const auto & f : frames) {bus_->send(f);}
    next += hold_period_;
    std::this_thread::sleep_until(next);
  }
}

void ArmDriver::cleanup()
{
  stopHold();
  if (bus_) {
    // 속도 제어 MKS는 마지막 속도를 계속 유지하므로 종료 전에 정지 명령
    scratch_.clear();
    for (auto & a : actuators_) {a->deactivateFrames(scratch_);}
    sendAll(scratch_, nullptr);
  }
  active_ = false;
  running_ = false;
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  bus_.reset();
  sim_bus_ = nullptr;
  actuators_.clear();
}

void ArmDriver::setMockPosition(size_t i, double q)
{
  if (auto * m = dynamic_cast<MockActuator *>(actuators_.at(i).get())) {
    m->setPosition(q);
  }
}

bool ArmDriver::read(std::vector<ActuatorState> & states, std::string * error)
{
  states.resize(actuators_.size());
  const auto now = SteadyClock::now();
  bool ok = true;
  std::ostringstream os;
  for (size_t i = 0; i < actuators_.size(); ++i) {
    states[i] = actuators_[i]->state();
    const auto & c = actuators_[i]->config();
    if (!actuators_[i]->usesBus() || !active_) {
      continue;
    }
    const double age = std::chrono::duration<double>(now - states[i].stamp).count();
    if (!states[i].valid || age > c.feedback_timeout) {
      os << c.name << ": 피드백 타임아웃(" << static_cast<int>(age * 1000) << " ms) ";
      ok = false;
    }
    if (states[i].error == AkServoActuator::kSingleTurnError && c.type == ActuatorType::AkServo) {
      os << c.name << ": AK 피드백이 360°에서 되돌아감 = Single-turn 모드 (Multi-turn은 전원 재투입 시 초기화됨 → "
         << "AK Config UI에서 Multi Mode 설정 후 재기동) ";
      ok = false;
    } else if (states[i].error == MksActuator::kEncoderJumpError && c.type == ActuatorType::Mks) {
      os << c.name << ": MKS 엔코더 급변 (드라이버 리셋/전원 순단 의심 → 위치 기준 상실, 시작 자세에서 재기동 필요) ";
      ok = false;
    } else if (states[i].error == MksActuator::kStallError && c.type == ActuatorType::Mks) {
      os << c.name << ": MKS 구속 보호 발생 (출력 차단, 명령 무시) → 걸림·과부하 원인 제거 후 'gc_motor_cli mks "
         << c.can_id << " release-stall' 하고 재기동 ";
      ok = false;
    } else if (states[i].error == MksActuator::kHoldFailError && c.type == ActuatorType::Mks) {
      os << c.name << ": MKS 위치 유지 실패 (유지 중 오차 증가 → 정지·재유지 반복: 외력·기구 걸림·탈조 의심, "
         << "전류 설정·기구 확인 후 재기동) ";
      ok = false;
    } else if (states[i].error != 0) {
      os << c.name << ": 드라이버 에러 코드 " << static_cast<int>(states[i].error) << ' ';
      ok = false;
    }
    if (states[i].temperature > c.max_temperature) {
      os << c.name << ": 과열 " << states[i].temperature << " C ";
      ok = false;
    }
  }
  if (bus_off_) {
    os << "CAN BUS-OFF ";
    ok = false;
  }
  if (!ok) {setError(error, os.str());}
  return ok;
}

bool ArmDriver::write(
  const std::vector<double> & positions, const std::vector<double> & velocities, std::string * error)
{
  if (positions.size() != actuators_.size() || velocities.size() != actuators_.size()) {
    setError(error, "명령 벡터 크기 불일치");
    return false;
  }
  scratch_.clear();
  for (size_t i = 0; i < actuators_.size(); ++i) {
    if (std::isnan(positions[i])) {
      continue;  // 아직 명령 없음 → 송신하지 않음 (모터는 현재 목표 유지)
    }
    if (!active_ && actuators_[i]->usesBus()) {
      continue;  // 비활성: 유지 스레드가 마지막 목표를 송신 중 → 목표 변경 금지
    }
    actuators_[i]->commandFrames(positions[i], velocities[i], scratch_);
  }
  if (!active_ || !bus_) {
    return true;  // mock만 있거나 비활성 → 버스 송신 없음
  }
  for (auto & a : actuators_) {a->pollFrames(scratch_);}
  return sendAll(scratch_, error);
}

}  // namespace gc_arm
