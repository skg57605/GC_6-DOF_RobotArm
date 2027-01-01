#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <map>
#include <thread>

#include "gc_arm_drivers/arm_driver.hpp"
#include "gc_arm_drivers/mks_protocol.hpp"
#include "gc_arm_drivers/simulated_bus.hpp"

using namespace gc_arm;
using namespace std::chrono_literals;

namespace
{

/// 현재 하드웨어 구성(AK 2대 + 42D 1대) + 나머지 mock
std::vector<JointConfig> partialArm()
{
  return {
    parseJointConfig("joint1", {{"type", "mock"}}),
    parseJointConfig("joint2", {{"type", "ak_servo"}, {"can_id", "101"}, {"ratio", "4"},
      {"ak_internal_ratio", "36"}, {"max_velocity", "2.0"}}),
    parseJointConfig("joint3", {{"type", "ak_servo"}, {"can_id", "102"}, {"ratio", "2"},
      {"ak_internal_ratio", "36"}, {"max_velocity", "2.0"}, {"direction", "-1"}}),
    parseJointConfig("joint4", {{"type", "mks"}, {"can_id", "2"}, {"ratio", "20"},
      {"max_velocity", "2.0"}, {"mks_max_rpm", "3000"}}),
    parseJointConfig("joint5", {{"type", "mock"}}),
    parseJointConfig("joint6", {{"type", "mock"}}),
  };
}

ArmDriver::Options simOptions()
{
  ArmDriver::Options o;
  o.can_interface = "sim";
  return o;
}

/// 목표로 일정 시간 명령을 보내며 100 Hz 루프 실행
void runLoop(ArmDriver & d, const std::vector<double> & target, std::chrono::milliseconds dur)
{
  std::vector<double> vel(target.size(), std::nan(""));
  const auto end = std::chrono::steady_clock::now() + dur;
  std::vector<ActuatorState> st;
  while (std::chrono::steady_clock::now() < end) {
    std::string err;
    d.read(st, &err);
    ASSERT_TRUE(d.write(target, vel, &err)) << err;
    std::this_thread::sleep_for(10ms);
  }
}

}  // namespace

TEST(ArmDriver, AllMockNeedsNoBus)
{
  ArmDriver d;
  std::vector<JointConfig> joints(6);
  for (int i = 0; i < 6; ++i) {joints[i].name = "j" + std::to_string(i);}
  ArmDriver::Options o;
  o.can_interface = "does_not_exist";  // 열지 않아야 함
  std::string err;
  ASSERT_TRUE(d.configure(o, joints, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<double> pos = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6}, vel(6, 0.0);
  ASSERT_TRUE(d.write(pos, vel, &err));
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  for (int i = 0; i < 6; ++i) {EXPECT_DOUBLE_EQ(st[i].position, pos[i]);}
}

TEST(ArmDriver, RejectsDuplicateIds)
{
  ArmDriver d;
  auto joints = partialArm();
  joints[2] = parseJointConfig("joint3", {{"type", "ak_servo"}, {"can_id", "101"}});
  std::string err;
  EXPECT_FALSE(d.configure(simOptions(), joints, &err));
  EXPECT_NE(err.find("중복"), std::string::npos);
}

TEST(ArmDriver, SimulatedPartialArmTracksTargets)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  ASSERT_NE(d.simulatedBus(), nullptr);
  EXPECT_TRUE(d.simulatedBus()->mksEnabled(2));  // activate 시 enable 송신

  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;

  const std::vector<double> target = {0.3, 0.5, -0.4, 0.8, -0.2, 0.1};
  runLoop(d, target, 1500ms);

  ASSERT_TRUE(d.read(st, &err)) << err;
  // AK 피드백 분해능 0.1 deg(출력축) → 관절 기준 더 작음. MKS는 count 분해능
  for (size_t i = 0; i < target.size(); ++i) {
    EXPECT_NEAR(st[i].position, target[i], 2e-3) << "joint" << i + 1;
  }
  // 시뮬레이터 내부 값으로 단위 변환 검증: joint2 0.5 rad × 4 = 2.0 rad = 114.59 deg
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 2.0 * 180.0 / M_PI, 0.2);
  // joint3 direction -1: -0.4 × 2 × -1 = 0.8 rad
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(102), 0.8 * 180.0 / M_PI, 0.2);
  // joint4: 0.8 × 20 = 16 rad → count
  EXPECT_NEAR(d.simulatedBus()->mksCounts(2), 16.0 * 16384 / (2 * M_PI), 2.0);
}

TEST(ArmDriver, SpeedLimitIsRespected)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  // max_velocity 2 rad/s → 0.5 s 후 joint2는 1.0 rad 근처까지만 이동 가능
  std::vector<double> target = {0, 10.0, 0, 0, 0, 0};
  runLoop(d, target, 500ms);
  std::vector<ActuatorState> st;
  d.read(st, &err);
  EXPECT_LT(st[1].position, 1.3);
  EXPECT_GT(st[1].position, 0.7);
}

TEST(ArmDriver, ZeroVelocityCommandStillConverges)
{
  // 속도 명령 0 + 먼 목표 (예: 추종 지연) → catch-up 항으로 수렴해야 함
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<double> target = {0, 0.4, -0.3, 0.6, 0, 0}, vel(6, 0.0);
  std::vector<ActuatorState> st;
  for (int k = 0; k < 150; ++k) {
    d.read(st, &err);
    ASSERT_TRUE(d.write(target, vel, &err)) << err;
    std::this_thread::sleep_for(10ms);
  }
  d.read(st, &err);
  for (size_t i = 0; i < target.size(); ++i) {
    EXPECT_NEAR(st[i].position, target[i], 3e-3) << "joint" << i + 1;
  }
}

TEST(ArmDriver, FeedbackTimeoutIsReported)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  d.simulatedBus()->setSilent(102, true);
  std::vector<double> pos(6, 0.0), vel(6, std::nan(""));
  std::vector<ActuatorState> st;
  for (int i = 0; i < 20; ++i) {
    d.write(pos, vel, &err);
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_FALSE(d.read(st, &err));
  EXPECT_NE(err.find("joint3"), std::string::npos) << err;
}

TEST(ArmDriver, DriverErrorIsReported)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  d.simulatedBus()->setAkError(101, 2);  // 과전류
  std::this_thread::sleep_for(30ms);
  std::vector<ActuatorState> st;
  EXPECT_FALSE(d.read(st, &err));
  EXPECT_NE(err.find("joint2"), std::string::npos) << err;
}

TEST(ArmDriver, ActivateFailsWhenMotorMissing)
{
  ArmDriver d;
  auto o = simOptions();
  o.activate_timeout = 200ms;
  std::string err;
  ASSERT_TRUE(d.configure(o, partialArm(), &err)) << err;
  d.simulatedBus()->setSilent(2, true);
  EXPECT_FALSE(d.activate(&err));
  EXPECT_NE(err.find("joint4"), std::string::npos) << err;
}

// ---- AK 회전수 처리: 전원 재투입 후 한 바퀴 내 위치만 남는 실기 동작 대응 ----

namespace
{

std::vector<JointConfig> akOnly(bool with_reference, bool require_multi_turn = false)
{
  std::map<std::string, std::string> p = {
    {"type", "ak_servo"}, {"can_id", "101"}, {"ratio", "4"}, {"ak_internal_ratio", "36"},
    {"max_velocity", "3.0"}, {"ak_require_multi_turn", require_multi_turn ? "true" : "false"}};
  if (with_reference) {
    p["startup_reference"] = std::to_string(M_PI / 2);  // 기준 자세: 관절 90°
  }
  return {parseJointConfig("joint2", p)};
}

void loop(ArmDriver & d, double q, std::chrono::milliseconds dur)
{
  std::vector<double> pos = {q}, vel = {std::nan("")};
  std::vector<ActuatorState> st;
  std::string err;
  const auto end = std::chrono::steady_clock::now() + dur;
  while (std::chrono::steady_clock::now() < end) {
    d.read(st, &err);
    ASSERT_TRUE(d.write(pos, vel, &err)) << err;
    std::this_thread::sleep_for(10ms);
  }
}

}  // namespace

TEST(AkTurns, UnwrapsAcross360WhenFeedbackWraps)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akOnly(false), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  ASSERT_TRUE(d.activate(&err)) << err;
  // 관절 2.0 rad → 액추에이터 8 rad = 458° : 피드백은 98°로 되돌아오지만 연속값으로 추적해야 함
  loop(d, 2.0, 3000ms);
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  EXPECT_NEAR(st[0].position, 2.0, 2e-3);
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 8.0 * 180.0 / M_PI, 0.3);
  // 되돌아올 때도 같은 경로로 (360° 점프 없이)
  loop(d, 0.0, 3000ms);
  d.read(st, &err);
  EXPECT_NEAR(st[0].position, 0.0, 2e-3);
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 0.0, 0.3);
}

TEST(AkTurns, StartupReferenceSelectsTurnAndCommandsMotorFrame)
{
  // 실제 관절 100° (액추에이터 400°) 상태에서 전원 재투입 → 모터는 40°로 보고
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akOnly(true), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 40.0);
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  ASSERT_EQ(d.startupLog().size(), 1u);

  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  EXPECT_NEAR(st[0].position, 100.0 * M_PI / 180.0, 2e-3) << d.startupLog()[0];

  // 현재 위치를 명령해도 모터가 360° 돌지 않아야 함 (모터 기준 40°로 송신)
  loop(d, 100.0 * M_PI / 180.0, 300ms);
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 40.0, 0.3);
  // 관절 +10° → 모터 +40°
  loop(d, 110.0 * M_PI / 180.0, 1500ms);
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 80.0, 0.3);
  d.read(st, &err);
  EXPECT_NEAR(st[0].position, 110.0 * M_PI / 180.0, 2e-3);
}

TEST(AkTurns, WithoutReferenceUsesRawAngle)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akOnly(false), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 40.0);
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  EXPECT_TRUE(d.startupLog().empty());
  std::vector<ActuatorState> st;
  d.read(st, &err);
  EXPECT_NEAR(st[0].position, 10.0 * M_PI / 180.0, 2e-3);  // 40° / 4
}

// ---- AK 명령 timeout(1 s) 시 토크 해제 대응: 비활성화 후 위치 유지 송신 ----

TEST(AkHold, DeactivateKeepsMotorEngaged)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  runLoop(d, {0, 0.3, -0.2, 0.5, 0, 0}, 800ms);
  const double before = d.simulatedBus()->akPositionDeg(101);
  d.deactivate();
  EXPECT_TRUE(d.holding());
  std::this_thread::sleep_for(1500ms);  // timeout(1 s)보다 길게
  EXPECT_FALSE(d.simulatedBus()->akReleased(101));
  EXPECT_FALSE(d.simulatedBus()->akReleased(102));
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), before, 0.2);
}

TEST(AkHold, WriteWhileInactiveDoesNotChangeHoldTarget)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  runLoop(d, {0, 0.3, 0, 0, 0, 0}, 800ms);
  const double before = d.simulatedBus()->akPositionDeg(101);
  d.deactivate();
  std::vector<double> pos = {0, 1.0, 0, 0, 0, 0}, vel(6, std::nan(""));
  for (int i = 0; i < 30; ++i) {
    ASSERT_TRUE(d.write(pos, vel, &err));
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), before, 0.2);
}

TEST(AkHold, ReactivateStopsHoldAndResumesControl)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  runLoop(d, {0, 0.3, 0, 0, 0, 0}, 800ms);
  d.deactivate();
  std::this_thread::sleep_for(200ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  EXPECT_FALSE(d.holding());
  runLoop(d, {0, 0.6, 0, 0, 0, 0}, 1000ms);
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  EXPECT_NEAR(st[1].position, 0.6, 3e-3);
}

TEST(AkHold, NeverActivatedMotorIsNotEngaged)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  d.deactivate();  // 활성화한 적 없음 → 유지 송신 없음
  EXPECT_FALSE(d.holding());
  const size_t sent = d.simulatedBus()->sentFrames();
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(d.simulatedBus()->sentFrames(), sent);
}

TEST(AkHold, SimulatorReleasesWithoutCommands)
{
  // 시뮬레이터 자체 검증: 명령이 끊기면 timeout 후 해제 (실기 동작 재현)
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), partialArm(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  runLoop(d, {0, 0.1, 0, 0, 0, 0}, 300ms);
  std::this_thread::sleep_for(1300ms);  // write 없음, deactivate 없음
  EXPECT_TRUE(d.simulatedBus()->akReleased(101));
}

// ---- MKS 엔코더 부호 반대 (실기 J4: F4/F5 명령 +20° → 0x31 -20°) ----

TEST(MksSign, InvertedEncoderWithCorrectSignDoesNotJumpAndTracks)
{
  auto joints = partialArm();
  joints[3] = parseJointConfig("joint4", {{"type", "mks"}, {"can_id", "2"}, {"ratio", "20"},
    {"max_velocity", "2.0"}, {"mks_max_rpm", "3000"}, {"mks_encoder_sign", "-1"}});
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), joints, &err)) << err;
  auto * sim = d.simulatedBus();
  // 모터 내부 좌표 +909 (엔코더는 -909로 보고)
  sim->addMks(2, 909);
  sim->setMksEncoderInverted(2, true);
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  runLoop(d, {0, 0, 0, st[3].position, 0, 0}, 300ms);  // 현재 위치 유지
  EXPECT_NEAR(sim->mksCounts(2), 909, 2) << "활성화 직후 점프하면 안 됨";
  runLoop(d, {0, 0, 0, 0.3, 0, 0}, 1500ms);
  d.read(st, &err);
  EXPECT_NEAR(st[3].position, 0.3, 3e-3);
}

TEST(MksSign, WrongSignWouldJump)
{
  // 부호 설정을 빠뜨리면 활성화 직후 반대 위치로 이동함을 확인 (보정 필요성 시험)
  auto joints = partialArm();
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), joints, &err)) << err;
  auto * sim = d.simulatedBus();
  sim->addMks(2, 909);
  sim->setMksEncoderInverted(2, true);
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  runLoop(d, {0, 0, 0, st[3].position, 0, 0}, 500ms);
  EXPECT_NEAR(sim->mksCounts(2), -909, 2);
}

// ---- 가동범위 밖에서 시작 시 기동 거부 (실기: J1 MKS 좌표가 -10050°로 남은 상황) ----

TEST(ActivateRange, RefusesWhenJointStartsOutsideLimits)
{
  auto joints = partialArm();
  joints[3] = parseJointConfig("joint4", {{"type", "mks"}, {"can_id", "2"}, {"ratio", "20"},
    {"max_velocity", "2.0"}, {"mks_max_rpm", "3000"}, {"mks_encoder_sign", "1"},
    {"min_position", "-1.0"}, {"max_position", "1.0"}});
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), joints, &err)) << err;
  // 모터축 30 rad → 관절 1.5 rad (범위 ±1.0 밖)
  d.simulatedBus()->addMks(2, static_cast<int64_t>(30.0 * 16384 / (2 * M_PI)));
  EXPECT_FALSE(d.activate(&err));
  EXPECT_NE(err.find("joint4"), std::string::npos) << err;
  // 모터가 움직이지 않았어야 함
  std::this_thread::sleep_for(100ms);
  EXPECT_NEAR(d.simulatedBus()->mksCounts(2), 30.0 * 16384 / (2 * M_PI), 2);
}

TEST(ActivateRange, AcceptsSlightlyOutsideWithinMargin)
{
  auto joints = partialArm();
  joints[3] = parseJointConfig("joint4", {{"type", "mks"}, {"can_id", "2"}, {"ratio", "20"},
    {"mks_encoder_sign", "1"}, {"min_position", "-1.0"}, {"max_position", "1.0"}});
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), joints, &err)) << err;
  d.simulatedBus()->addMks(2, static_cast<int64_t>(20.0 * 1.03 * 16384 / (2 * M_PI)));  // 1.03 rad
  EXPECT_TRUE(d.activate(&err)) << err;
}

// ---- MKS 드라이버 리셋(엔코더 0 초기화) 감지 ----

namespace
{
std::vector<JointConfig> armWithRealisticJ4()
{
  auto joints = partialArm();
  joints[3] = parseJointConfig("joint4", {{"type", "mks"}, {"can_id", "2"}, {"ratio", "20"},
    {"max_velocity", "1.5"}, {"mks_max_rpm", "600"}, {"mks_encoder_sign", "1"}});
  return joints;
}
}  // namespace

TEST(MksReset, EncoderJumpIsReportedAsError)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), armWithRealisticJ4(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  runLoop(d, {0, 0, 0, 0.8, 0, 0}, 2000ms);  // J4: 0.8 rad × 20 = 16 rad 모터
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  ASSERT_NEAR(st[3].position, 0.8, 5e-3);
  d.simulatedBus()->resetMks(2);  // 엔코더 0으로 (관절은 그대로인데 값만 점프)
  std::vector<double> pos = {0, 0, 0, 0.8, 0, 0}, vel(6, std::nan(""));
  for (int i = 0; i < 5; ++i) {
    d.write(pos, vel, &err);  // 폴링 송신
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_FALSE(d.read(st, &err));
  EXPECT_NE(err.find("joint4"), std::string::npos) << err;
  EXPECT_NE(err.find("MKS"), std::string::npos) << err;
}

TEST(MksReset, NormalFastMotionIsNotAJump)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), armWithRealisticJ4(), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  runLoop(d, {0, 0, 0, 1.5, 0, 0}, 1500ms);   // 최대 속도로 이동
  runLoop(d, {0, 0, 0, -1.5, 0, 0}, 2500ms);  // 반대 방향 최대 속도
  std::vector<ActuatorState> st;
  EXPECT_TRUE(d.read(st, &err)) << err;
}

// ---- AK Single-turn 모드 감지 (실기: Multi-turn 설정이 전원 재투입 시 초기화) ----

TEST(AkSingleTurn, WrapInFeedbackStopsByDefault)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akOnly(false, true), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 350.0);
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<double> pos = {350.0 / 4 * M_PI / 180 + 0.1}, vel = {std::nan("")};  // 360 넘는 쪽으로
  std::vector<ActuatorState> st;
  bool failed = false;
  for (int i = 0; i < 200 && !failed; ++i) {
    d.write(pos, vel, &err);
    std::this_thread::sleep_for(10ms);
    failed = !d.read(st, &err);
  }
  EXPECT_TRUE(failed);
  EXPECT_NE(err.find("Single-turn"), std::string::npos) << err;
}

TEST(AkSingleTurn, NoWrapNoError)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akOnly(false, true), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 100.0);
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 30.0 * M_PI / 180, 1500ms);  // 100° → 120° (경계 안)
  std::vector<ActuatorState> st;
  EXPECT_TRUE(d.read(st, &err)) << err;
}

// ---- AK 속도 제어 (모터 Single 모드 그대로, PC 위치 루프) ----

namespace
{

std::vector<JointConfig> akVelocity(bool with_reference = true)
{
  std::map<std::string, std::string> p = {
    {"type", "ak_servo"}, {"can_id", "101"}, {"ratio", "4"}, {"ak_internal_ratio", "36"},
    {"max_velocity", "1.0"}, {"control", "velocity"}};  // ak_require_multi_turn 기본값(true) 유지
  if (with_reference) {p["startup_reference"] = std::to_string(M_PI / 2);}
  return {parseJointConfig("joint2", p)};
}

}  // namespace

TEST(AkVelocity, CrossesSingleTurnBoundaryWithoutError)
{
  // 실기 J2 상황: 전원 투입 시 모터 0.6° (경계 바로 옆), 관절 기준 90°
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akVelocity(), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 0.6);
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  const double q0 = st[0].position;
  EXPECT_NEAR(q0, (360.0 + 0.6) / 4 * M_PI / 180, 2e-3);

  // 관절 -10° → 모터 -40°: 피드백이 360 쪽으로 되돌아가지만 오류 없이 추종
  const double q1 = q0 - 10.0 * M_PI / 180;
  std::vector<double> pos = {q1}, vel = {std::nan("")};
  for (int i = 0; i < 250; ++i) {
    ASSERT_TRUE(d.read(st, &err)) << err;
    ASSERT_TRUE(d.write(pos, vel, &err)) << err;
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(d.read(st, &err)) << err;
  EXPECT_NEAR(st[0].position, q1, 0.004);
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 0.6 - 40.0, 1.0);
}

TEST(AkVelocity, RespectsVelocityLimit)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akVelocity(false), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  // 먼 목표: 관절 속도는 max_velocity(1 rad/s) 이하여야 함
  std::vector<double> pos = {2.0}, vel = {std::nan("")};
  std::vector<ActuatorState> st;
  double vmax = 0.0;
  for (int i = 0; i < 100; ++i) {
    d.read(st, &err);
    vmax = std::max(vmax, std::fabs(st[0].velocity));
    ASSERT_TRUE(d.write(pos, vel, &err)) << err;
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_LE(vmax, 1.0 + 0.02);
  EXPECT_GT(vmax, 0.8);
}

TEST(AkVelocity, HoldKeepsPositionAndEngaged)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akVelocity(false), &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.3, 1500ms);
  std::vector<ActuatorState> st;
  d.read(st, &err);
  ASSERT_NEAR(st[0].position, 0.3, 0.004);
  // 비활성화 중 외란: 모터 위치를 강제로 바꿔도 유지 스레드가 목표로 되돌림
  d.deactivate();
  d.simulatedBus()->setAkPosition(101, (0.3 + 0.05) * 4 * 180 / M_PI);
  std::this_thread::sleep_for(1500ms);
  EXPECT_FALSE(d.simulatedBus()->akReleased(101));
  EXPECT_NEAR(d.simulatedBus()->akPositionDeg(101), 0.3 * 4 * 180 / M_PI, 1.0);
}

TEST(AkVelocity, ParsesControlMode)
{
  EXPECT_EQ(akVelocity()[0].control, ControlMode::Velocity);
  EXPECT_THROW(parseJointConfig("j", {{"type", "ak_servo"}, {"can_id", "1"}, {"control", "torque"}}),
    std::invalid_argument);
}

// ---- MKS 속도 제어 (0xF6 + PC 위치 루프) ----

namespace
{

JointConfig mksVelocity(int encoder_sign, int speed_sign, double ratio = 20.0)
{
  return parseJointConfig("joint4", {
    {"type", "mks"}, {"can_id", "2"}, {"ratio", std::to_string(ratio)}, {"max_velocity", "1.0"},
    {"mks_max_rpm", "3000"}, {"control", "velocity"},
    {"mks_encoder_sign", std::to_string(encoder_sign)}, {"mks_speed_sign", std::to_string(speed_sign)}});
}

}  // namespace

TEST(MksVelocity, TracksTargetWithSpeedCommands)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.5, 2000ms);
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  EXPECT_NEAR(st[0].position, 0.5, 0.003);
}

TEST(MksVelocity, InvertedEncoderAndSpeedDirectionsAreHandled)
{
  // 실기 J4: 엔코더 부호 반대 / J1: 속도 명령 방향 반대 → 각각 설정으로 보정
  for (auto [enc_inv, spd_inv] : {std::pair{true, false}, std::pair{false, true}, std::pair{true, true}}) {
    ArmDriver d;
    std::string err;
    const int enc_sign = enc_inv ? -1 : 1;
    const int spd_sign = (spd_inv ? -1 : 1) * (enc_inv ? -1 : 1);  // +rpm일 때 원시 엔코더 방향
    ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(enc_sign, spd_sign)}, &err)) << err;
    d.simulatedBus()->setMksEncoderInverted(2, enc_inv);
    d.simulatedBus()->setMksSpeedInverted(2, spd_inv);
    ASSERT_TRUE(d.activate(&err)) << err;
    loop(d, -0.3, 1500ms);
    std::vector<ActuatorState> st;
    ASSERT_TRUE(d.read(st, &err)) << enc_inv << spd_inv << err;
    EXPECT_NEAR(st[0].position, -0.3, 0.003) << "enc_inv=" << enc_inv << " spd_inv=" << spd_inv;
  }
}

TEST(MksVelocity, DeactivateStopsAndHoldKeepsTarget)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.3, 1500ms);
  d.deactivate();
  const double target_counts = 0.3 * 20 * mks::kCountsPerRev / (2 * M_PI);
  std::this_thread::sleep_for(1000ms);
  EXPECT_NEAR(d.simulatedBus()->mksCounts(2), target_counts, 100.0);  // 데드밴드 0.0015 rad ≈ 78 count
  d.cleanup();
}

TEST(MksVelocity, DeactivateWhileMovingStopsInPlace)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  // 먼 목표로 움직이는 중에 정리
  std::vector<double> pos = {1.5}, vel = {std::nan("")};
  std::vector<ActuatorState> st;
  for (int i = 0; i < 30; ++i) {
    d.read(st, &err);
    d.write(pos, vel, &err);
    std::this_thread::sleep_for(10ms);
  }
  auto * sim = d.simulatedBus();
  ASSERT_NE(sim->mksVelocityCps(2), 0.0);
  // 이동 중 비활성화 → 즉시 속도 0, 남은 목표(1.5 rad)로 가지 않고 그 자리 근처에서 유지
  d.deactivate();
  d.read(st, &err);
  const double q_stop = st[0].position;
  std::this_thread::sleep_for(800ms);
  d.read(st, &err);
  EXPECT_NEAR(st[0].position, q_stop, 0.01);
  EXPECT_LT(st[0].position, 1.0);
}

TEST(MksVelocity, ParsesSpeedSign)
{
  EXPECT_EQ(mksVelocity(1, -1).mks_speed_sign, -1);
  EXPECT_THROW(parseJointConfig("j", {{"type", "mks"}, {"can_id", "1"}, {"mks_speed_sign", "2"}}),
    std::invalid_argument);
}

TEST(MksVelocity, DirectDriveSettlesWithoutTwitching)
{
  // 직결(J1): 1 rpm = 6°/s → 목표 근처에서는 0xF5 위치 유지로 넘어가 ±1 rpm 펄스가 없어야 함
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1, 1.0)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.2, 1500ms);
  std::vector<double> pos = {0.2}, vel = {std::nan("")};
  std::vector<ActuatorState> st;
  int moving = 0;
  for (int i = 0; i < 100; ++i) {
    d.read(st, &err);
    ASSERT_TRUE(d.write(pos, vel, &err)) << err;
    if (std::fabs(d.simulatedBus()->mksVelocityCps(2)) > 1.0) {++moving;}
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(moving, 0);
  d.read(st, &err);
  EXPECT_NEAR(st[0].position, 0.2, 0.0015);
}

TEST(MksVelocity, HoldStaysLatchedWhenDisturbed)
{
  // 0xF5 유지 중 오버슈트/외란으로 오차가 커져도 명령 목표가 그대로면 0xF6으로 돌아가지 않아야 함
  // (돌아가면 직결 J1에서 0xF6 ↔ 0xF5 헌팅 → 계속 진동)
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1, 1.0)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.2, 1500ms);
  ASSERT_TRUE(d.simulatedBus()->mksPositionMode(2));
  // 모터축 약 3° (약 137 counts) 밀어냄 → 2×settle(1.5°)보다 큼
  d.simulatedBus()->nudgeMks(2, 137.0);
  std::vector<double> pos = {0.2}, vel = {0.0};
  std::vector<ActuatorState> st;
  for (int i = 0; i < 100; ++i) {
    d.read(st, &err);
    ASSERT_TRUE(d.write(pos, vel, &err)) << err;
    EXPECT_TRUE(d.simulatedBus()->mksPositionMode(2)) << "i=" << i;
    std::this_thread::sleep_for(10ms);
  }
  d.read(st, &err);
  EXPECT_NEAR(st[0].position, 0.2, 0.0015);  // MKS 자체 위치 루프로 복귀
  // 명령이 움직이면 다시 속도 제어로
  pos = {0.3}; vel = {0.5};
  d.read(st, &err);
  ASSERT_TRUE(d.write(pos, vel, &err)) << err;
  std::this_thread::sleep_for(20ms);
  EXPECT_FALSE(d.simulatedBus()->mksPositionMode(2));
}

// ---- 안전 기능: AK 시작 창, MKS 구속 보호, 위치 유지 실패 ----

namespace
{
/// J2 비슷한 구성: ratio 2 (후보 간격 180°), 기준 90°, 가동범위 -10~190°
std::vector<JointConfig> akWindowed()
{
  return {parseJointConfig("joint2", {
    {"type", "ak_servo"}, {"can_id", "101"}, {"ratio", "2"}, {"ak_internal_ratio", "36"},
    {"max_velocity", "3.0"}, {"startup_reference", std::to_string(M_PI / 2)},
    {"min_position", std::to_string(-10.0 * M_PI / 180)}, {"max_position", std::to_string(190.0 * M_PI / 180)}})};
}
}  // namespace

TEST(StartupWindow, WindowCoversEveryWrongPoseInsideLimits)
{
  // half 90°, 가동범위 최대 |d| = 100° + 5° → 2·90 - 105 = 75°, 0.75·90 = 67.5° → 67.5°
  AkServoActuator a(akWindowed()[0]);
  EXPECT_NEAR(a.startupWindow() * 180 / M_PI, 67.5, 0.01);
  // J2 실기: 44/19, -10~190 → 2·77.7 - 105 ≈ 50.5°
  auto j2 = akWindowed()[0];
  j2.ratio = 44.0 / 19.0;
  EXPECT_NEAR(AkServoActuator(j2).startupWindow() * 180 / M_PI, 2 * 180 * 19.0 / 44.0 - 105.0, 0.01);
  // 가동범위가 너무 넓어 보장 불가 → 0 (검사 생략)
  auto wide = akWindowed()[0];
  wide.ratio = 4.0;
  EXPECT_EQ(AkServoActuator(wide).startupWindow(), 0.0);
}

TEST(StartupWindow, RefusesStartFarFromReference)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akWindowed(), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 320.0);  // 관절 160° = 기준 +70° (허용 ±67.5°)
  std::this_thread::sleep_for(30ms);
  EXPECT_FALSE(d.activate(&err));
  EXPECT_NE(err.find("joint2"), std::string::npos) << err;
  EXPECT_NE(err.find("허용"), std::string::npos) << err;
}

TEST(StartupWindow, AcceptsStartNearReference)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akWindowed(), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 300.0);  // 관절 150° = 기준 +60°
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(d.activate(&err)) << err;
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  EXPECT_NEAR(st[0].position, 150.0 * M_PI / 180, 2e-3);
}

TEST(StartupWindow, WrongTurnBeyondWindowIsCaught)
{
  // 실제 관절 190° (기준 +100°, 창 밖) → 모터는 380° = 20°로 보고 → 후보 선택은 10°(기준 -80°)
  // 잘못된 회전수지만 -80°는 허용 ±67.5° 밖으로 보이므로 거부되어야 함
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), akWindowed(), &err)) << err;
  d.simulatedBus()->setAkWrapFeedback(true);
  d.simulatedBus()->setAkPosition(101, 20.0);
  std::this_thread::sleep_for(30ms);
  EXPECT_FALSE(d.activate(&err)) << err;
}

TEST(MksSafety, StallProtectionIsReported)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.2, 800ms);
  std::vector<ActuatorState> st;
  ASSERT_TRUE(d.read(st, &err)) << err;
  d.simulatedBus()->setMksStalled(2, true);
  std::vector<double> pos = {0.2}, vel = {std::nan("")};
  bool failed = false;
  for (int i = 0; i < 60 && !failed; ++i) {  // 조회 주기 약 0.2 s
    d.write(pos, vel, &err);
    std::this_thread::sleep_for(10ms);
    failed = !d.read(st, &err);
  }
  ASSERT_TRUE(failed);
  EXPECT_NE(err.find("구속"), std::string::npos) << err;
  EXPECT_NE(err.find("release-stall"), std::string::npos) << err;
}

TEST(MksSafety, NormalOperationHasNoStallOrHoldError)
{
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1, 1.0)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.3, 1000ms);
  loop(d, -0.2, 1500ms);
  loop(d, -0.2, 1000ms);
  std::vector<ActuatorState> st;
  EXPECT_TRUE(d.read(st, &err)) << err;
}

TEST(MksSafety, RepeatedHoldRestartsAreReported)
{
  // 0xF5를 거부하는 모터(위치를 못 잡음) + 외란 → 정지·재유지 반복 → 위치 유지 실패
  ArmDriver d;
  std::string err;
  ASSERT_TRUE(d.configure(simOptions(), {mksVelocity(1, 1, 1.0)}, &err)) << err;
  ASSERT_TRUE(d.activate(&err)) << err;
  loop(d, 0.2, 1500ms);
  ASSERT_TRUE(d.simulatedBus()->mksPositionMode(2));
  d.simulatedBus()->setMksIgnorePosition(2, true);
  d.simulatedBus()->nudgeMks(2, 300.0);  // 모터축 약 6.6°
  std::vector<double> pos = {0.2}, vel = {0.0};
  std::vector<ActuatorState> st;
  bool failed = false;
  for (int i = 0; i < 400 && !failed; ++i) {
    d.write(pos, vel, &err);
    std::this_thread::sleep_for(10ms);
    failed = !d.read(st, &err);
  }
  ASSERT_TRUE(failed);
  EXPECT_NE(err.find("유지 실패"), std::string::npos) << err;
}
