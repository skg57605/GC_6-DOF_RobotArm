// gc_motor_cli — Phase 0 모터/버스 테스트 도구
//
// 단일 CAN 버스(can0)에 연결된 CubeMars AK(Servo 모드)와 MKS SERVO42D/57D를
// 개별 구동/조회하고, 혼합 버스 부하·응답성을 측정한다.
// 사용법: gc_motor_cli --help

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <cstdlib>
#include <vector>

#include "gc_arm_drivers/ak_servo_protocol.hpp"
#include "gc_arm_drivers/joint_conversions.hpp"
#include "gc_arm_drivers/mks_protocol.hpp"
#include "gc_arm_drivers/socketcan.hpp"
#include "gc_arm_drivers/tracking_analysis.hpp"

using namespace gc_arm;
using Clock = std::chrono::steady_clock;
using std::chrono::duration;
using std::chrono::microseconds;
using std::chrono::milliseconds;

namespace
{

std::atomic<bool> g_stop{false};
void onSignal(int) {g_stop = true;}

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------- 인자 파싱
struct Args
{
  std::vector<std::string> pos;               // 위치 인자
  std::map<std::string, std::string> opt;     // --key value

  bool has(const std::string & k) const {return opt.count(k) > 0;}
  std::string str(const std::string & k, const std::string & def) const
  {
    auto it = opt.find(k);
    return it == opt.end() ? def : it->second;
  }
  double num(const std::string & k, double def) const
  {
    auto it = opt.find(k);
    return it == opt.end() ? def : std::stod(it->second);
  }
  std::vector<int> list(const std::string & k) const
  {
    std::vector<int> out;
    auto it = opt.find(k);
    if (it == opt.end()) {return out;}
    std::stringstream ss(it->second);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      if (!tok.empty()) {out.push_back(std::stoi(tok, nullptr, 0));}
    }
    return out;
  }
};

const std::set<std::string> kFlagOptions = {"yes", "hold", "help", "no_return", "short_path_guard"};

Args parseArgs(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    std::string s = argv[i];
    if (s == "-h") {s = "--help";}
    if (s == "-i") {s = "--iface";}
    if (s.rfind("--", 0) == 0 && s.size() > 2) {
      std::string key = s.substr(2);
      auto isNumber = [](const std::string & t) {
          char * end = nullptr;
          std::strtod(t.c_str(), &end);
          return !t.empty() && end && *end == '\0';
        };
      if (kFlagOptions.count(key)) {
        // 값 없이 쓰는 옵션. 단, 바로 뒤가 숫자면 값으로 받음 (예: move --hold 2 → 2 s, bustest --hold → 1)
        if (i + 1 < argc && isNumber(argv[i + 1])) {
          a.opt[key] = argv[++i];
        } else {
          a.opt[key] = "1";
        }
      } else if (i + 1 < argc) {
        a.opt[key] = argv[++i];
      } else {
        throw std::runtime_error("옵션 값 누락: " + s);
      }
    } else {
      a.pos.push_back(s);
    }
  }
  return a;
}

// ---------------------------------------------------------------- 공통 헬퍼
double secondsSince(Clock::time_point t0)
{
  return duration<double>(Clock::now() - t0).count();
}

bool sendFrame(SocketCan & bus, const CanFrame & f)
{
  auto r = bus.send(f);
  if (r != SocketCan::SendResult::Ok) {
    std::fprintf(stderr, "[송신 실패] %s : %s\n", toString(f).c_str(), bus.lastError().c_str());
    return false;
  }
  return true;
}

/// deadline까지 수신 프레임마다 handler 호출. handler가 true를 반환하면 즉시 종료하고 true 반환
bool receiveUntil(
  SocketCan & bus, Clock::time_point deadline, const std::function<bool(const CanFrame &)> & handler)
{
  CanFrame f;
  while (!g_stop) {
    auto now = Clock::now();
    if (now >= deadline) {return false;}
    auto remain = std::chrono::duration_cast<microseconds>(deadline - now);
    if (bus.receive(f, remain)) {
      if (handler(f)) {return true;}
    }
  }
  return false;
}

std::optional<ak::servo::Feedback> waitAkFeedback(SocketCan & bus, uint8_t id, milliseconds timeout)
{
  std::optional<ak::servo::Feedback> out;
  receiveUntil(bus, Clock::now() + timeout, [&](const CanFrame & f) {
      auto fb = ak::servo::parseFeedback(f);
      if (fb && fb->driver_id == id) {out = fb; return true;}
      return false;
    });
  return out;
}

/// MKS 명령 송신 후, 같은 ID·명령코드의 응답 프레임 대기
std::optional<CanFrame> mksTransact(SocketCan & bus, const CanFrame & req, milliseconds timeout)
{
  if (!sendFrame(bus, req)) {return std::nullopt;}
  std::optional<CanFrame> out;
  receiveUntil(bus, Clock::now() + timeout, [&](const CanFrame & f) {
      if (!f.extended && !f.error && f.id == req.id && mks::checkCrc(f) && f.data[0] == req.data[0]) {
        out = f;
        return true;
      }
      return false;
    });
  return out;
}

std::optional<int64_t> mksReadEncoder(SocketCan & bus, uint16_t id, milliseconds timeout)
{
  auto r = mksTransact(bus, mks::makeReadEncoderAddition(id), timeout);
  return r ? mks::parseEncoderAddition(*r) : std::nullopt;
}

void printAkFeedback(const ak::servo::Feedback & fb)
{
  std::printf(
    "AK  id=%3u  pos=%9.1f deg  spd=%8.0f erpm  cur=%6.2f A  temp=%3d C  err=%u(%s)\n",
    fb.driver_id, fb.position_deg, fb.speed_erpm, fb.current_a, fb.temperature_c, fb.error,
    ak::servo::errorString(fb.error));
}

std::string decodeFrame(const CanFrame & f)
{
  char buf[256];
  if (f.error) {
    return "CAN 에러 프레임: " + describeErrorFrame(f);
  }
  if (auto fb = ak::servo::parseFeedback(f)) {
    std::snprintf(
      buf, sizeof(buf), "AK 피드백 id=%u pos=%.1fdeg spd=%.0ferpm cur=%.2fA T=%dC err=%u(%s)",
      fb->driver_id, fb->position_deg, fb->speed_erpm, fb->current_a, fb->temperature_c, fb->error,
      ak::servo::errorString(fb->error));
    return buf;
  }
  if (f.extended) {
    std::snprintf(
      buf, sizeof(buf), "AK 명령? packet=%u id=%u", (f.id >> 8) & 0xFF, f.id & 0xFF);
    return buf;
  }
  if (auto cmd = mks::responseCmd(f)) {
    if (auto enc = mks::parseEncoderAddition(f)) {
      std::snprintf(
        buf, sizeof(buf), "MKS id=%u 엔코더=%lld (%.2f deg)", f.id,
        static_cast<long long>(*enc), mks::countsToDeg(*enc));
      return buf;
    }
    if (auto e = mks::parseEncoderCarry(f)) {
      std::snprintf(buf, sizeof(buf), "MKS id=%u 엔코더 carry=%d value=%u", f.id, e->carry, e->value);
      return buf;
    }
    if (auto spd = mks::parseSpeed(f)) {
      std::snprintf(buf, sizeof(buf), "MKS id=%u 속도=%d rpm", f.id, *spd);
      return buf;
    }
    if (f.dlc == 3) {
      const char * desc = "";
      if (*cmd == 0xF1) {desc = mks::queryStatusString(f.data[1]);}
      if (*cmd == 0xF4 || *cmd == 0xF5 || *cmd == 0xFD || *cmd == 0xFE) {
        desc = mks::positionStatusString(f.data[1]);
      }
      std::snprintf(
        buf, sizeof(buf), "MKS id=%u cmd=0x%02X status=%u %s", f.id, *cmd, f.data[1], desc);
      return buf;
    }
    std::snprintf(buf, sizeof(buf), "MKS id=%u cmd=0x%02X (CRC OK)", f.id, *cmd);
    return buf;
  }
  return "(미해석 — MKS CRC 불일치 또는 기타 장치, AK MIT 응답일 수 있음)";
}

// ---------------------------------------------------------------- monitor
int cmdMonitor(SocketCan & bus)
{
  std::printf("버스 모니터링 중... (Ctrl+C 종료)\n");
  auto t0 = Clock::now();
  CanFrame f;
  while (!g_stop) {
    if (bus.receive(f, milliseconds(100))) {
      std::printf("%10.4f  %-28s %s\n", secondsSince(t0), toString(f).c_str(), decodeFrame(f).c_str());
      std::fflush(stdout);
    }
  }
  return 0;
}

// ---------------------------------------------------------------- AK
/// sweep 결과 요약: 지연 시간, 진폭 비율, 보정 전후 RMS 오차
void printTracking(const std::vector<double> & t, const std::vector<double> & tgt, const std::vector<double> & meas)
{
  auto r = analysis::analyzeTracking(t, tgt, meas);
  if (!r.valid) {
    std::printf("추종 분석: 샘플 부족\n");
    return;
  }
  std::printf("추종 분석: 지연 %.0f ms, 진폭 비율 %.2f, RMS 오차 %.2f deg → 지연 보정 시 %.2f deg\n",
    r.delay_s * 1000.0, r.amplitude_ratio, r.rms_error, r.rms_after_delay);
  if (r.rms_after_delay < 0.35 * r.rms_error) {
    std::printf("  → 오차 대부분이 시간 지연: 목표를 약 %.0f ms 앞당겨 보내면 크게 줄어듦\n", r.delay_s * 1000.0);
  } else {
    std::printf("  → 지연 보정 후에도 오차가 남음: 진폭 감소/형상 왜곡 (게인·속도 제한 영향)\n");
  }
}

int akSweep(SocketCan & bus, uint8_t id, const Args & a)
{
  if (a.pos.size() < 5) {
    std::fprintf(stderr, "사용법: ak <id> sweep <진폭deg> <주기s> [--cycles N] [--rate Hz] [--spd erpm] [--acc erpm/s2] [--lookahead s] [--csv 파일]\n");
    return 1;
  }
  const double amp = std::stod(a.pos[3]);
  const double period = std::stod(a.pos[4]);
  const double cycles = a.num("cycles", 3);
  const double rate = a.num("rate", 100);
  const double spd = a.num("spd", 10000);
  const double acc = a.num("acc", 30000);
  const double lookahead = a.num("lookahead", 0.0);  // [s] 송신 목표를 이만큼 앞당김 (분석은 원래 목표 기준)

  auto fb0 = waitAkFeedback(bus, id, milliseconds(1000));
  if (!fb0) {
    std::fprintf(stderr, "AK id=%u 피드백 없음 (업로드 주기 설정/배선 확인)\n", id);
    return 1;
  }
  const double p0 = fb0->position_deg;
  std::printf("시작 위치 %.1f deg, 진폭 ±%.1f deg, 주기 %.2f s, %g회, %g Hz\n", p0, amp, period, cycles, rate);

  std::ofstream csv;
  if (a.has("csv")) {
    csv.open(a.str("csv", ""));
    csv << "t,target_deg,meas_deg,speed_erpm,current_a,temp_c\n";
  }

  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  const auto t0 = Clock::now();
  auto next = t0;
  std::optional<ak::servo::Feedback> last;
  double max_err = 0.0;
  size_t fb_count = 0;
  std::vector<double> log_t, log_tgt, log_meas;
  while (!g_stop) {
    const double t = secondsSince(t0);
    if (t > cycles * period) {break;}
    const double target = p0 + amp * std::sin(2.0 * kPi * t / period);
    const double target_cmd = p0 + amp * std::sin(2.0 * kPi * (t + lookahead) / period);
    sendFrame(bus, ak::servo::makePositionSpeed(id, target_cmd, spd, acc));
    next += dt;
    receiveUntil(bus, next, [&](const CanFrame & f) {
        auto fb = ak::servo::parseFeedback(f);
        if (fb && fb->driver_id == id) {last = fb; ++fb_count;}
        return false;
      });
    if (last) {
      max_err = std::max(max_err, std::fabs(target - last->position_deg));
      log_t.push_back(t);
      log_tgt.push_back(target);
      log_meas.push_back(last->position_deg);
      if (csv) {
        csv << t << ',' << target << ',' << last->position_deg << ',' << last->speed_erpm << ','
            << last->current_a << ',' << static_cast<int>(last->temperature_c) << '\n';
      }
    }
  }
  sendFrame(bus, ak::servo::makePositionSpeed(id, p0, spd, acc));
  const double elapsed = secondsSince(t0);
  std::printf(
    "완료: 피드백 %.1f Hz, 최대 |목표-측정| %.2f deg (피드백 지연 포함)\n", fb_count / elapsed, max_err);
  printTracking(log_t, log_tgt, log_meas);
  return 0;
}

/// 목표에 도달할 때까지 위치-속도 명령을 계속 송신 (모터 timeout 방지), 이후 유지/관찰
int akMove(SocketCan & bus, uint8_t id, const Args & a)
{
  if (a.pos.size() < 4) {
    std::fprintf(stderr,
      "사용법: ak <id> move <목표deg> [--spd 3000] [--acc 10000] [--rate 100] [--tol 0.5] [--timeout_s 15]\n"
      "                    [--max_current 2.5] [--hold 초] [--observe 초] [--short_path_guard]\n"
      "  보호: 피드백 0.3 s 끊김 또는 |전류| > max_current 이면 즉시 송신 중단,\n"
      "        목표 거리 + 30° 이상 돌면 속도 0 명령 후 중단(과이동)\n"
      "  --hold    : 도달 후 목표를 계속 송신하며 유지하는 시간\n"
      "  --observe : 이후 송신을 멈추고 위치·전류 관찰 (모터 timeout 동작 확인용)\n");
    return 1;
  }
  const double target = std::stod(a.pos[3]);
  const double spd = a.num("spd", 3000);
  const double acc = a.num("acc", 10000);
  const double rate = a.num("rate", 100);
  const double tol = a.num("tol", 0.5);
  const double timeout_s = a.num("timeout_s", 15);
  const double hold_s = a.num("hold", 0);
  const double observe_s = a.num("observe", 0);
  const double max_current = a.num("max_current", 2.5);
  // 최단 경로 가드: 모터가 단일 회전(Single) 모드에서 목표를 어떻게 해석하는지 시험할 때 사용.
  // 실제 이동량(360 경계를 이어 붙인 값)이 최단 경로 반대 방향으로 3° 넘거나, 최단 거리 + 10°를 넘으면 중단
  const bool short_guard = a.has("short_path_guard");
  constexpr double kFeedbackLossS = 0.3;
  constexpr double kOvertravelDeg = 30.0;

  auto fb0 = waitAkFeedback(bus, id, milliseconds(1000));
  if (!fb0) {
    std::fprintf(stderr, "AK id=%u 피드백 없음\n", id);
    return 1;
  }
  std::printf("시작 %.1f deg → 목표 %.1f deg (%.0f ERPM, %.0f ERPM/s, %g Hz 송신)\n",
    fb0->position_deg, target, spd, acc, rate);

  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  std::optional<ak::servo::Feedback> last = fb0;
  auto last_rx = Clock::now();
  std::string abort_reason;
  // send=true 구간에서 보호 조건 위반 시 abort_reason 설정 후 false 반환
  auto pump = [&](Clock::time_point until, bool send) {
      auto next = Clock::now();
      while (!g_stop && Clock::now() < until) {
        if (send) {
          if (secondsSince(last_rx) > kFeedbackLossS) {
            abort_reason = "피드백 끊김 (" + std::to_string(static_cast<int>(secondsSince(last_rx) * 1000)) + " ms)";
            return false;
          }
          if (std::fabs(last->current_a) > max_current) {
            char b[96];
            std::snprintf(b, sizeof(b), "전류 %.2f A > 제한 %.2f A (걸림/기구 한계 의심)", last->current_a, max_current);
            abort_reason = b;
            return false;
          }
          if (last->error != 0) {
            abort_reason = std::string("드라이버 에러 ") + ak::servo::errorString(last->error);
            return false;
          }
          sendFrame(bus, ak::servo::makePositionSpeed(id, target, spd, acc));
        }
        next += dt;
        receiveUntil(bus, next, [&](const CanFrame & f) {
            auto fb = ak::servo::parseFeedback(f);
            if (fb && fb->driver_id == id) {last = fb; last_rx = Clock::now();}
            return false;
          });
      }
      return true;
    };
  auto aborted = [&]() {
      std::fprintf(stderr, "⛔ 중단: %s — 송신 멈춤 (모터는 timeout 후 동작). 마지막 pos=%.1f deg\n",
        abort_reason.c_str(), last->position_deg);
      return 3;
    };

  // 1) 이동
  const auto t0 = Clock::now();
  double next_print = 0.0;
  bool reached = false;
  // 360 경계를 이어 붙인 실제 이동량
  const double start_raw = last->position_deg;
  double prev_raw = start_raw, travel = 0.0;
  double d_short = std::fmod(target - start_raw, 360.0);
  if (d_short > 180.0) {d_short -= 360.0;}
  if (d_short < -180.0) {d_short += 360.0;}
  if (short_guard) {
    std::printf("최단 경로 가드: 최단 이동 %+.1f deg 예상\n", d_short);
  }
  while (!g_stop && secondsSince(t0) < timeout_s) {
    if (!pump(Clock::now() + dt, true)) {return aborted();}
    double dr = last->position_deg - prev_raw;
    if (dr > 180.0) {dr -= 360.0;}
    if (dr < -180.0) {dr += 360.0;}
    travel += dr;
    prev_raw = last->position_deg;
    // 과이동 가드(항상): 목표까지 거리보다 크게 더 돌면 모터의 위치 기준이 피드백과 다름(모드 이상) → 속도 0으로 정지
    if (std::fabs(travel) > std::fabs(target - start_raw) + kOvertravelDeg) {
      const auto t_stop = Clock::now() + milliseconds(300);
      while (Clock::now() < t_stop) {
        sendFrame(bus, ak::servo::makeRpm(id, 0.0));
        std::this_thread::sleep_for(milliseconds(10));
      }
      std::fprintf(stderr,
        "⛔ 과이동: 실제 이동 %+.1f deg > 예상 %.1f deg + %.0f → 속도 0 후 송신 중단 (1 s 뒤 토크 해제)\n"
        "   모터 내부 위치 기준이 피드백과 다름 → 모터 전원 재투입 권장\n",
        travel, std::fabs(target - start_raw), kOvertravelDeg);
      return 5;
    }
    if (short_guard) {
      const double dir = d_short >= 0 ? 1.0 : -1.0;
      if (travel * dir < -3.0 || std::fabs(travel) > std::fabs(d_short) + 10.0) {
        // 현재 위치 유지 명령 후 중단
        sendFrame(bus, ak::servo::makePositionSpeed(id, last->position_deg, spd, acc));
        std::fprintf(stderr, "⛔ 최단 경로 가드: 실제 이동 %+.1f deg (예상 %+.1f deg) → 정지\n", travel, d_short);
        return 4;
      }
    }
    const double t = secondsSince(t0);
    if (t >= next_print) {
      std::printf("  %5.2fs  pos=%9.1f deg  이동 %+7.1f deg  spd=%7.0f erpm  cur=%6.2f A\n",
        t, last->position_deg, travel, last->speed_erpm, last->current_a);
      next_print += 0.2;
    }
    if (std::fabs(last->position_deg - target) < tol && std::fabs(last->speed_erpm) < 50) {
      reached = true;
      break;
    }
  }
  std::printf("%s: pos=%.1f deg (%.2f s)\n", reached ? "도달" : "시간 초과/중단", last->position_deg, secondsSince(t0));

  // 2) 유지
  if (hold_s > 0 && !g_stop) {
    if (!pump(Clock::now() + std::chrono::duration_cast<Clock::duration>(duration<double>(hold_s)), true)) {
      return aborted();
    }
    std::printf("유지 %.1f s 후: pos=%.1f deg cur=%.2f A\n", hold_s, last->position_deg, last->current_a);
  }

  // 3) 송신 중단 후 관찰 (모터 timeout 동작)
  if (observe_s > 0 && !g_stop) {
    std::printf("송신 중단 → %.1f s 관찰 (모터 timeout 이후 위치 유지/토크 해제 여부)\n", observe_s);
    const auto t1 = Clock::now();
    double np = 0.0;
    while (!g_stop && secondsSince(t1) < observe_s) {
      pump(Clock::now() + dt, false);
      const double t = secondsSince(t1);
      if (t >= np) {
        std::printf("  +%5.2fs  pos=%9.1f deg  cur=%6.2f A\n", t, last->position_deg, last->current_a);
        np += 0.25;
      }
    }
  }
  return reached ? 0 : 2;
}

/// 실험: UART(COMM_*) 명령을 VESC 방식 CAN 전달 패킷(CAN_PACKET_PROCESS_SHORT_BUFFER = 8)으로 송신.
/// CubeMars 설명서의 COMM_SET_POS_MULTI(92) 등은 UART 프로토콜 명령이며, CAN 전달 지원 여부는 미확인.
int akComm(SocketCan & bus, uint8_t id, const Args & a)
{
  if (a.pos.size() < 4) {
    std::fprintf(stderr,
      "사용법: ak <id> comm <cmd> [byte ...] [--yes]   (실험: UART COMM 명령을 CAN 패킷 8로 전달)\n"
      "  예) ak 101 comm 92   COMM_SET_POS_MULTI 후보\n");
    return 1;
  }
  if (!a.has("yes")) {
    std::fprintf(stderr, "⚠ 실험 명령: 실기에서 92 송신 직후 모터가 고속 회전함(인자 형식 미확인).\n"
      "  링크를 분리해 모터가 자유롭게 돌아도 되는 상태에서만 --yes 추가\n");
    return 1;
  }
  CanFrame f;
  f.extended = true;
  f.id = (8u << 8) | id;
  f.data[0] = 0;  // 응답 받을 송신자 ID (PC = 0)
  f.data[1] = 0;  // send mode 0: 처리 후 응답
  size_t n = 2;
  for (size_t i = 3; i < a.pos.size() && n < 8; ++i) {
    f.data[n++] = static_cast<uint8_t>(std::stoi(a.pos[i], nullptr, 0));
  }
  f.dlc = static_cast<uint8_t>(n);

  auto before = waitAkFeedback(bus, id, milliseconds(500));
  if (before) {std::printf("송신 전: "); printAkFeedback(*before);}
  std::printf("송신: %s\n", toString(f).c_str());
  if (!sendFrame(bus, f)) {return 1;}
  int others = 0;
  receiveUntil(bus, Clock::now() + milliseconds(500), [&](const CanFrame & r) {
      if (!r.error && r.extended && (r.id >> 8) != ak::servo::kFeedbackPacketId) {
        std::printf("응답 후보: %s\n", toString(r).c_str());
        ++others;
      }
      return false;
    });
  if (others == 0) {std::printf("피드백 외 응답 없음 (명령 무시되었을 수 있음)\n");}
  if (auto after = waitAkFeedback(bus, id, milliseconds(500))) {std::printf("송신 후: "); printAkFeedback(*after);}
  return 0;
}

/// 속도 루프(mode 3) + PC 위치 루프로 이동. 모터가 Single 모드여도 360° 경계를 넘어 이동 가능.
/// 목표는 시작 피드백과 같은 좌표에서 이어 붙인(연속) 출력축 각도 [deg]: 예) 350°에서 400 → +50°
int akVmove(SocketCan & bus, uint8_t id, const Args & a)
{
  if (a.pos.size() < 4) {
    std::fprintf(stderr,
      "사용법: ak <id> vmove <목표deg(연속)> [--kp 8] [--vmax 60] [--acc 240] [--tol 0.3] [--rate 100]\n"
      "                     [--timeout_s 20] [--max_current 2.5] [--hold 초] [--pp 14] [--gear 36]\n"
      "  출력축 기준. 속도 = kp × 오차, |속도| ≤ vmax [deg/s], 가속 ≤ acc [deg/s²]\n"
      "  보호: 피드백 0.3 s 끊김, 과전류, 드라이버 에러, 목표 거리 + 30° 초과 이동 → 속도 0 후 중단\n");
    return 1;
  }
  const double target = std::stod(a.pos[3]);
  const double kp = a.num("kp", 8.0);
  const double vmax = a.num("vmax", 60.0);
  const double acc = a.num("acc", 240.0);
  const double tol = a.num("tol", 0.3);
  const double rate = a.num("rate", 100.0);
  const double timeout_s = a.num("timeout_s", 20.0);
  const double max_current = a.num("max_current", 2.5);
  const double hold_s = a.num("hold", 0.0);
  const double erpm_per_dps = a.num("pp", 14.0) * a.num("gear", 36.0) / 6.0;  // ERPM / (출력축 deg/s)

  auto fb0 = waitAkFeedback(bus, id, milliseconds(1000));
  if (!fb0) {
    std::fprintf(stderr, "AK id=%u 피드백 없음\n", id);
    return 1;
  }
  double prev_raw = fb0->position_deg, pos = fb0->position_deg;
  const double start = pos;
  std::optional<ak::servo::Feedback> last = fb0;
  auto last_rx = Clock::now();
  std::printf("시작 %.1f deg → 목표 %.1f deg (이동 %+.1f), kp %.1f, vmax %.0f deg/s, acc %.0f deg/s²\n",
    start, target, target - start, kp, vmax, acc);

  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  double v_cmd = 0.0;
  auto stop = [&](const char * why) {
      const auto t_stop = Clock::now() + milliseconds(300);
      while (Clock::now() < t_stop) {
        sendFrame(bus, ak::servo::makeRpm(id, 0.0));
        std::this_thread::sleep_for(milliseconds(10));
      }
      std::fprintf(stderr, "⛔ 중단: %s — 속도 0 후 송신 멈춤 (1 s 뒤 토크 해제). pos=%.1f deg\n", why, pos);
      return 3;
    };
  const auto t0 = Clock::now();
  std::optional<Clock::time_point> reached_at;
  double next_print = 0.0;
  auto next = Clock::now();
  while (!g_stop) {
    const double t = secondsSince(t0);
    if (secondsSince(last_rx) > 0.3) {return stop("피드백 끊김");}
    if (std::fabs(last->current_a) > max_current) {return stop("과전류 (걸림/기구 한계 의심)");}
    if (last->error != 0) {return stop("드라이버 에러");}
    if (std::fabs(pos - start) > std::fabs(target - start) + 30.0) {return stop("과이동");}
    const double err = target - pos;
    double v = std::clamp(kp * err, -vmax, vmax);
    const double dv = acc / rate;
    v = std::clamp(v, v_cmd - dv, v_cmd + dv);
    v_cmd = v;
    sendFrame(bus, ak::servo::makeRpm(id, v * erpm_per_dps));
    if (t >= next_print) {
      std::printf("  %5.2fs  연속 %8.1f deg (피드백 %6.1f)  오차 %+7.2f  명령 %+6.1f deg/s  cur=%5.2f A\n",
        t, pos, last->position_deg, err, v, last->current_a);
      next_print += 0.2;
    }
    if (!reached_at && std::fabs(err) < tol) {
      reached_at = Clock::now();
      std::printf("도달: 연속 %.1f deg, 피드백 %.1f deg (%.2f s)\n", pos, last->position_deg, t);
      if (hold_s <= 0) {break;}
    }
    if (reached_at && secondsSince(*reached_at) >= hold_s) {
      std::printf("유지 %.1f s 후: 연속 %.1f deg, 오차 %+.2f deg, cur=%.2f A\n", hold_s, pos, target - pos, last->current_a);
      break;
    }
    if (!reached_at && t > timeout_s) {return stop("시간 초과");}
    next += dt;
    receiveUntil(bus, next, [&](const CanFrame & f) {
        auto fb = ak::servo::parseFeedback(f);
        if (fb && fb->driver_id == id) {
          double d = fb->position_deg - prev_raw;
          if (d > 180.0) {d -= 360.0;}
          if (d < -180.0) {d += 360.0;}
          pos += d;
          prev_raw = fb->position_deg;
          last = fb;
          last_rx = Clock::now();
        }
        return false;
      });
  }
  // 종료: 속도 0을 잠시 보내 정지 (이후 1 s 뒤 토크 해제)
  for (int i = 0; i < 20; ++i) {
    sendFrame(bus, ak::servo::makeRpm(id, 0.0));
    std::this_thread::sleep_for(milliseconds(10));
  }
  return reached_at ? 0 : 2;
}

int cmdAk(SocketCan & bus, const Args & a)
{
  if (a.pos.size() < 3) {
    std::fprintf(stderr, "사용법: ak <id> <status|pos|posspd|move|vmove|rpm|current|brake|release|origin|sweep> ...\n");
    return 1;
  }
  const uint8_t id = static_cast<uint8_t>(std::stoi(a.pos[1], nullptr, 0));
  const std::string sub = a.pos[2];
  auto arg = [&](size_t i) -> double {
      if (a.pos.size() <= i) {throw std::runtime_error("인자 부족: ak " + sub);}
      return std::stod(a.pos[i]);
    };

  if (sub == "status") {
    const int count = static_cast<int>(a.num("count", 1));
    for (int i = 0; i < count && !g_stop; ++i) {
      auto fb = waitAkFeedback(bus, id, milliseconds(1000));
      if (!fb) {
        std::fprintf(stderr, "AK id=%u 피드백 없음 (1s). 업로드 주기 설정/비트레이트/배선 확인\n", id);
        return 1;
      }
      printAkFeedback(*fb);
    }
    return 0;
  }
  if (sub == "sweep") {
    return akSweep(bus, id, a);
  }
  if (sub == "move") {
    return akMove(bus, id, a);
  }
  if (sub == "vmove") {
    return akVmove(bus, id, a);
  }
  if (sub == "comm") {
    return akComm(bus, id, a);
  }

  CanFrame f;
  if (sub == "pos") {
    f = ak::servo::makePosition(id, arg(3));
  } else if (sub == "posspd") {
    f = ak::servo::makePositionSpeed(id, arg(3), a.num("spd", 10000), a.num("acc", 30000));
  } else if (sub == "rpm") {
    f = ak::servo::makeRpm(id, arg(3));
  } else if (sub == "current") {
    f = ak::servo::makeCurrent(id, arg(3));
  } else if (sub == "brake") {
    f = ak::servo::makeCurrentBrake(id, arg(3));
  } else if (sub == "release") {
    f = ak::servo::makeCurrent(id, 0.0);
  } else if (sub == "origin") {
    const std::string m = a.pos.size() > 3 ? a.pos[3] : "temp";
    ak::servo::OriginMode mode = ak::servo::OriginMode::Temporary;
    if (m == "perm") {
      if (!a.has("yes")) {
        std::fprintf(stderr, "영구 원점은 플래시에 저장됩니다. 계속하려면 --yes 추가\n");
        return 1;
      }
      mode = ak::servo::OriginMode::Permanent;
    } else if (m == "default") {
      mode = ak::servo::OriginMode::RestoreDefault;
    }
    f = ak::servo::makeSetOrigin(id, mode);
  } else {
    std::fprintf(stderr, "알 수 없는 ak 명령: %s\n", sub.c_str());
    return 1;
  }

  std::printf("송신: %s\n", toString(f).c_str());
  if (!sendFrame(bus, f)) {return 1;}
  if (auto fb = waitAkFeedback(bus, id, milliseconds(300))) {printAkFeedback(*fb);}
  return 0;
}

// ---------------------------------------------------------------- MKS
int mksSweep(SocketCan & bus, uint16_t id, const Args & a)
{
  if (a.pos.size() < 5) {
    std::fprintf(stderr,
      "사용법: mks <id> sweep <진폭deg> <주기s> [--mode pos|speed] [--cycles N] [--rate Hz]\n"
      "                       [--rpm 최대rpm|auto] [--vmax deg/s] [--acc 0-255] [--kp 1/s] [--lookahead s] [--csv 파일]\n"
      "  --rpm auto: ros2_control 드라이버와 같은 방식으로 매 주기 속도 제한 계산\n"
      "  speed 모드: 시작 전 +2 rpm 0.3 s로 방향 자동 판정(--speed_sign ±1로 지정 가능), 기본 상한 vmax/6 rpm\n"
      "  보호: |목표-측정| > max(2x진폭, 20 deg) 이면 즉시 정지\n"
      "              (목표 속도 x1.5, 하한 vmax x0.2, + 위치 오차 x2/s, 상한 vmax)\n");
    return 1;
  }
  const double amp = std::stod(a.pos[3]);
  const double period = std::stod(a.pos[4]);
  const std::string mode = a.str("mode", "pos");
  const double cycles = a.num("cycles", 3);
  const double rate = a.num("rate", 100);
  const bool auto_rpm = a.str("rpm", "") == "auto";
  const double vmax_deg_s = a.num("vmax", 60.0);
  const bool rpm_from_vmax = auto_rpm || (mode == "speed" && !a.has("rpm"));
  const uint16_t max_rpm = rpm_from_vmax ?
    static_cast<uint16_t>(std::max(1.0, std::ceil(vmax_deg_s / 6.0))) :
    static_cast<uint16_t>(a.num("rpm", 300));
  // 폭주 보호: 목표-측정 오차가 이 값을 넘으면 즉시 정지
  const double abort_err = std::max(2.0 * std::fabs(amp), 20.0);
  // 드라이버(MksActuator)와 같은 속도 제한 계산용 설정 (모터축 기준, ratio 1)
  JointConfig speed_cfg;
  speed_cfg.max_velocity = conv::deg2rad(vmax_deg_s);
  const uint8_t acc = static_cast<uint8_t>(a.num("acc", 0));
  const double kp = a.num("kp", 5.0);
  const double lookahead = a.num("lookahead", 0.0);  // [s] pos 모드 송신 목표 앞당김  // speed 모드 외부 위치루프 게인 [1/s]

  auto c0 = mksReadEncoder(bus, id, milliseconds(100));
  if (!c0) {
    std::fprintf(stderr, "MKS id=%u 엔코더 응답 없음\n", id);
    return 1;
  }
  double p0 = mks::countsToDeg(*c0);

  // 속도 명령(0xF6) 방향과 엔코더 방향 관계 확인 (실측 J1: +rpm → 엔코더 감소 → 그대로면 폭주)
  int speed_sign = 1;
  if (mode == "speed") {
    if (a.has("speed_sign")) {
      speed_sign = a.num("speed_sign", 1) < 0 ? -1 : 1;
    } else {
      mksTransact(bus, mks::makeEnable(id, true), milliseconds(200));
      sendFrame(bus, mks::makeSpeed(id, 2, 0));
      std::this_thread::sleep_for(milliseconds(300));
      sendFrame(bus, mks::makeSpeed(id, 0, 0));
      std::this_thread::sleep_for(milliseconds(150));
      auto c1 = mksReadEncoder(bus, id, milliseconds(100));
      if (!c1) {std::fprintf(stderr, "방향 확인 실패: 엔코더 응답 없음\n"); return 1;}
      const double moved = mks::countsToDeg(*c1 - *c0);
      if (std::fabs(moved) < 0.5) {
        std::fprintf(stderr, "방향 확인 실패: +2 rpm 0.3 s 동안 %.2f deg만 이동 (enable/전류 확인)\n", moved);
        return 1;
      }
      speed_sign = moved > 0 ? 1 : -1;
      std::printf("속도 방향 확인: +2 rpm → 엔코더 %+.2f deg → speed_sign %+d\n", moved, speed_sign);
      c0 = mksReadEncoder(bus, id, milliseconds(100));
      if (!c0) {return 1;}
      p0 = mks::countsToDeg(*c0);
    }
  }
  std::printf("모드=%s%s 시작 %.2f deg, 진폭 ±%.1f deg, 주기 %.2f s, %g Hz\n",
    mode.c_str(), auto_rpm ? " (rpm auto)" : "", p0, amp, period, rate);

  std::ofstream csv;
  if (a.has("csv")) {
    csv.open(a.str("csv", ""));
    csv << "t,target_deg,meas_deg,cmd_rpm\n";
  }

  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  const auto t0 = Clock::now();
  auto next = t0;
  double max_err = 0.0;
  size_t replies = 0, ticks = 0;
  std::vector<double> log_t, log_tgt, log_meas;
  std::optional<double> meas;

  while (!g_stop) {
    const double t = secondsSince(t0);
    if (t > cycles * period) {break;}
    const double w = 2.0 * kPi / period;
    const double target = p0 + amp * std::sin(w * t);
    const double v_ff = amp * w * std::cos(w * t);  // deg/s
    int cmd_rpm = 0;
    ++ticks;
    next += dt;

    if (mode == "speed") {
      // 1) 위치 읽기 → 2) 속도 명령 (v_ff + kp·오차)
      sendFrame(bus, mks::makeReadEncoderAddition(id));
      receiveUntil(bus, next - dt / 2, [&](const CanFrame & f) {
          if (f.id == id) {
            if (auto enc = mks::parseEncoderAddition(f)) {meas = mks::countsToDeg(*enc); ++replies; return true;}
          }
          return false;
        });
      const double err = meas ? target - *meas : 0.0;
      const double v = v_ff + kp * err;           // deg/s
      cmd_rpm = static_cast<int>(std::lround(v / 6.0));  // 1 rpm = 6 deg/s (분해능 한계)
      cmd_rpm = std::clamp(cmd_rpm, -static_cast<int>(max_rpm), static_cast<int>(max_rpm));
      sendFrame(bus, mks::makeSpeed(id, speed_sign * cmd_rpm, acc));
    } else {
      uint16_t rpm_now = max_rpm;
      if (auto_rpm) {
        const double err = meas ? target - *meas : 0.0;
        const double lim = conv::jointSpeedLimit(speed_cfg, conv::deg2rad(v_ff), conv::deg2rad(err));
        rpm_now = static_cast<uint16_t>(std::clamp(std::lround(conv::radSToRpm(lim)), 1L, static_cast<long>(max_rpm)));
        cmd_rpm = rpm_now;
      }
      const double target_cmd = target + v_ff * lookahead;
      sendFrame(bus, mks::makePosAbsAxis(id, rpm_now, acc,
        static_cast<int32_t>(std::lround(mks::degToCounts(target_cmd)))));
      sendFrame(bus, mks::makeReadEncoderAddition(id));
    }

    receiveUntil(bus, next, [&](const CanFrame & f) {
        if (f.id == id) {
          if (auto enc = mks::parseEncoderAddition(f)) {meas = mks::countsToDeg(*enc); ++replies;}
        }
        return false;
      });

    if (meas && std::fabs(target - *meas) > abort_err) {
      if (mode == "speed") {
        sendFrame(bus, mks::makeSpeed(id, 0, 0));
        sendFrame(bus, mks::makeEmergencyStop(id));
      } else {
        sendFrame(bus, mks::makePosAbsAxis(id, max_rpm, acc,
          static_cast<int32_t>(std::lround(mks::degToCounts(*meas)))));
      }
      std::fprintf(stderr, "⛔ 폭주 보호: |목표-측정| %.1f deg > %.1f deg → 정지 후 중단 (t=%.2f s)\n",
        std::fabs(target - *meas), abort_err, t);
      return 3;
    }
    if (meas) {
      max_err = std::max(max_err, std::fabs(target - *meas));
      log_t.push_back(t);
      log_tgt.push_back(target);
      log_meas.push_back(*meas);
      if (csv) {csv << t << ',' << target << ',' << *meas << ',' << cmd_rpm << '\n';}
    }
  }
  if (mode == "speed") {
    sendFrame(bus, mks::makeSpeed(id, 0, acc));
  } else {
    sendFrame(bus, mks::makePosAbsAxis(id, max_rpm, acc, static_cast<int32_t>(*c0)));
  }
  std::printf("완료: 엔코더 응답 %zu/%zu, 최대 |목표-측정| %.2f deg\n", replies, ticks, max_err);
  printTracking(log_t, log_tgt, log_meas);
  return 0;
}

/// 엔코더 값이 일정해질 때까지 대기 (MKS 명령 응답(CanRsp)을 끈 경우에도 동작).
/// 50 ms 간격으로 0x31을 읽어 변화 ≤ 2 count가 4회 연속이면 정지로 판단
bool mksWaitSettled(SocketCan & bus, uint16_t id, double timeout_s = 5.0)
{
  const auto t0 = Clock::now();
  std::this_thread::sleep_for(milliseconds(100));
  std::optional<int64_t> prev;
  int stable = 0;
  while (secondsSince(t0) < timeout_s && !g_stop) {
    auto c = mksReadEncoder(bus, id, milliseconds(50));
    if (c && prev && std::llabs(*c - *prev) <= 2) {
      if (++stable >= 4) {return true;}
    } else {
      stable = 0;
    }
    if (c) {prev = c;}
    std::this_thread::sleep_for(milliseconds(50));
  }
  return false;
}

/// 상대 이동(0xF4)으로 명령 방향과 엔코더(0x31) 방향의 부호 관계를 확인 → mks_encoder_sign
int mksSignCheck(SocketCan & bus, uint16_t id, const Args & a)
{
  const double deg = a.num("deg", 10.0);
  const uint16_t rpm = static_cast<uint16_t>(a.num("rpm", 30));
  const auto timeout = milliseconds(200);

  auto r0 = mksReadEncoder(bus, id, timeout);
  if (!r0) {std::fprintf(stderr, "MKS id=%u 응답 없음\n", id); return 1;}
  mksTransact(bus, mks::makeEnable(id, true), timeout);  // 응답(CanRsp)이 꺼져 있어도 동작
  auto wait_stop = [&]() {return mksWaitSettled(bus, id);};
  const int32_t rel = static_cast<int32_t>(std::lround(mks::degToCounts(deg)));
  std::printf("상대 이동 +%.1f deg (모터축) 명령 → 엔코더 변화 확인\n", deg);
  mksTransact(bus, mks::makePosRelAxis(id, rpm, 50, rel), timeout);
  if (!wait_stop()) {std::fprintf(stderr, "정지 확인 실패\n"); return 1;}
  auto r1 = mksReadEncoder(bus, id, timeout);
  // 원위치
  mksTransact(bus, mks::makePosRelAxis(id, rpm, 50, -rel), timeout);
  wait_stop();
  if (!r1) {std::fprintf(stderr, "엔코더 읽기 실패\n"); return 1;}
  const double d = mks::countsToDeg(*r1 - *r0);
  std::printf("엔코더 변화 %+.2f deg\n", d);
  if (std::fabs(std::fabs(d) - deg) > 0.3 * deg) {
    std::fprintf(stderr, "변화량이 명령과 크게 다름 (구속/부하/설정 확인) → 판정 보류\n");
    return 2;
  }
  const int sign = d > 0 ? 1 : -1;
  std::printf("결과: 명령과 엔코더 부호가 %s → joints.yaml 해당 관절에  mks_encoder_sign: %d\n",
    sign > 0 ? "같음" : "반대", sign);

  // 속도 명령(0xF6) 방향: +rpm으로 잠깐 돌려 엔코더 증감 확인 후 원위치
  const int test_rpm = static_cast<int>(a.num("speed_rpm", 5));
  std::this_thread::sleep_for(milliseconds(200));
  auto s0 = mksReadEncoder(bus, id, timeout);
  if (!s0) {std::fprintf(stderr, "엔코더 읽기 실패\n"); return 1;}
  std::printf("속도 명령 +%d rpm 0.4 s → 엔코더 변화 확인\n", test_rpm);
  sendFrame(bus, mks::makeSpeed(id, test_rpm, 0));
  std::this_thread::sleep_for(milliseconds(400));
  sendFrame(bus, mks::makeSpeed(id, 0, 0));
  std::this_thread::sleep_for(milliseconds(300));
  auto s1 = mksReadEncoder(bus, id, timeout);
  if (!s1) {std::fprintf(stderr, "엔코더 읽기 실패\n"); return 1;}
  const double ds = mks::countsToDeg(*s1 - *s0);
  // 원위치 (위치 명령 좌표 = 엔코더 × sign)
  const int32_t back = static_cast<int32_t>(-sign * (*s1 - *s0));
  mksTransact(bus, mks::makePosRelAxis(id, rpm, 50, back), timeout);
  wait_stop();
  std::printf("엔코더 변화 %+.2f deg (기대 크기 약 %.1f deg)\n", ds, test_rpm * 6.0 * 0.4);
  if (std::fabs(ds) < 0.5) {
    std::fprintf(stderr, "속도 명령에 거의 움직이지 않음 → 판정 보류 (enable/전류/모드 확인)\n");
    return 2;
  }
  std::printf("결과: +rpm에 엔코더 %s → joints.yaml 해당 관절에  mks_speed_sign: %d\n",
    ds > 0 ? "증가" : "감소", ds > 0 ? 1 : -1);
  return 0;
}

/// 계단 응답 측정: 상대 이동(0xF4) 후 엔코더를 고속 폴링 → 오버슈트, 정착 시간, 정상 오차, 잔류 진동
int mksStep(SocketCan & bus, uint16_t id, const Args & a)
{
  if (a.pos.size() < 4) {
    std::fprintf(stderr,
      "사용법: mks <id> step <deg> [--rpm 60] [--acc 50] [--duration 2] [--rate 100] [--csv 파일] [--no_return 1]\n"
      "  deg: 모터축 기준 상대 이동량\n");
    return 1;
  }
  const double deg = std::stod(a.pos[3]);
  const uint16_t rpm = static_cast<uint16_t>(a.num("rpm", 60));
  const uint8_t acc = static_cast<uint8_t>(a.num("acc", 50));
  const double dur_s = a.num("duration", 2.0);
  const double rate = a.num("rate", 100);
  const auto timeout = milliseconds(20);

  auto r0 = mksReadEncoder(bus, id, milliseconds(200));
  if (!r0) {std::fprintf(stderr, "MKS id=%u 응답 없음\n", id); return 1;}
  mksTransact(bus, mks::makeEnable(id, true), milliseconds(200));

  const int32_t rel = static_cast<int32_t>(std::lround(mks::degToCounts(deg)));
  std::vector<double> t, d;
  const auto t0 = Clock::now();
  sendFrame(bus, mks::makePosRelAxis(id, rpm, acc, rel));
  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  auto next = t0;
  while (!g_stop && secondsSince(t0) < dur_s) {
    next += dt;
    if (auto r = mksReadEncoder(bus, id, timeout)) {
      t.push_back(secondsSince(t0));
      d.push_back(mks::countsToDeg(*r - *r0));
    }
    std::this_thread::sleep_until(next);
  }
  std::ofstream csv;
  if (a.has("csv")) {
    csv.open(a.str("csv", ""));
    csv << "t,delta_deg\n";
    for (size_t i = 0; i < t.size(); ++i) {csv << t[i] << ',' << d[i] << '\n';}
  }
  if (!a.has("no_return")) {
    std::this_thread::sleep_for(milliseconds(200));
    mksTransact(bus, mks::makePosRelAxis(id, rpm, acc, -rel), milliseconds(200));
  }
  if (t.size() < 20) {std::fprintf(stderr, "샘플 부족 (%zu)\n", t.size()); return 1;}

  // 부호 자동 판정 (명령/엔코더 부호 반대인 모터 대응): 진행 방향을 +로 맞춤
  const double T = std::fabs(deg);
  const size_t n = d.size(), tail = std::max<size_t>(5, n / 10);
  double final_raw = 0.0;
  for (size_t i = n - tail; i < n; ++i) {final_raw += d[i];}
  final_raw /= tail;
  const double sgn = final_raw >= 0 ? 1.0 : -1.0;
  for (auto & v : d) {v *= sgn;}
  const double fin = std::fabs(final_raw);
  double peak = 0.0, t_peak = 0.0, t10 = -1, t90 = -1;
  for (size_t i = 0; i < n; ++i) {
    if (d[i] > peak) {peak = d[i]; t_peak = t[i];}
    if (t10 < 0 && d[i] >= 0.1 * T) {t10 = t[i];}
    if (t90 < 0 && d[i] >= 0.9 * T) {t90 = t[i];}
  }
  const double band = std::max(0.02 * T, 0.2);
  double t_settle = 0.0;
  for (size_t i = 0; i < n; ++i) {
    if (std::fabs(d[i] - T) > band) {t_settle = t[i];}
  }
  double var = 0.0;
  for (size_t i = n - tail; i < n; ++i) {var += (d[i] - fin) * (d[i] - fin);}
  const double ripple = std::sqrt(var / tail);
  int crossings = 0;
  for (size_t i = 1; i < n; ++i) {
    if ((d[i - 1] - T) * (d[i] - T) < 0) {++crossings;}
  }

  std::printf("계단 응답 (MKS id=%u, 명령 %+.1f deg, %u rpm, acc %u, 샘플 %zu개 %.0f Hz)\n",
    id, deg, rpm, acc, n, n / dur_s);
  std::printf("  상승 시간(10→90%%) : %s\n", (t10 >= 0 && t90 >= 0) ? (std::to_string(static_cast<int>((t90 - t10) * 1000)) + " ms").c_str() : "목표 미도달");
  std::printf("  최대값            : %.2f deg (%.2f s) → 오버슈트 %.1f %%\n", peak, t_peak, (peak - T) / T * 100.0);
  std::printf("  목표 교차 횟수    : %d 회 (진동 횟수 지표)\n", crossings);
  std::printf("  정착 시간(±%.2f°) : %s\n", band, t_settle >= dur_s - 1.5 / rate ? "측정 시간 내 미정착" : (std::to_string(static_cast<int>(t_settle * 1000)) + " ms").c_str());
  std::printf("  최종값            : %.2f deg → 정상 오차 %+.2f deg, 마지막 구간 흔들림 %.2f deg rms\n", fin, fin - T, ripple);
  return 0;
}

/// 속도 명령(0xF6) + PC 위치 루프로 이동 (ROS 속도 제어와 같은 방식). 위치는 엔코더(0x31) 기준 모터축 deg
int mksVmove(SocketCan & bus, uint16_t id, const Args & a)
{
  if (a.pos.size() < 4 || !a.has("speed_sign")) {
    std::fprintf(stderr,
      "사용법: mks <id> vmove <목표deg(엔코더 기준 모터축)> --speed_sign ±1 [--kp 8] [--vmax 360] [--acc 1440]\n"
      "                      [--tol 0.5] [--rate 100] [--timeout_s 20] [--hold 초] [--max_rpm 300]\n"
      "  --speed_sign: signcheck 결과의 mks_speed_sign (틀리면 반대로 폭주 → 보호가 멈춤)\n"
      "  보호: 엔코더 응답 0.3 s 끊김, 오차가 0.3 s 동안 커지기만 함(방향 오류), 목표 거리 + 30° 초과 → 정지\n");
    return 1;
  }
  const double target = std::stod(a.pos[3]);
  const int speed_sign = a.num("speed_sign", 1) < 0 ? -1 : 1;
  const double kp = a.num("kp", 8.0);
  const double vmax = a.num("vmax", 360.0);   // 모터축 deg/s
  const double acc = a.num("acc", 1440.0);    // 모터축 deg/s²
  const double tol = a.num("tol", 0.5);
  const double rate = a.num("rate", 100.0);
  const double timeout_s = a.num("timeout_s", 20.0);
  const double hold_s = a.num("hold", 0.0);
  const int max_rpm = static_cast<int>(a.num("max_rpm", 300));

  auto c0 = mksReadEncoder(bus, id, milliseconds(200));
  if (!c0) {std::fprintf(stderr, "MKS id=%u 엔코더 응답 없음\n", id); return 1;}
  mksTransact(bus, mks::makeEnable(id, true), milliseconds(200));
  double pos = mks::countsToDeg(*c0);
  const double start = pos;
  std::printf("시작 %.2f deg → 목표 %.2f deg (이동 %+.2f), kp %.1f, vmax %.0f deg/s, speed_sign %+d\n",
    start, target, target - start, kp, vmax, speed_sign);

  auto stop = [&](const char * why) {
      for (int i = 0; i < 3; ++i) {sendFrame(bus, mks::makeSpeed(id, 0, 0));}
      std::fprintf(stderr, "⛔ 중단: %s — 속도 0. pos=%.2f deg\n", why, pos);
      return 3;
    };
  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  const auto t0 = Clock::now();
  auto last_rx = Clock::now();
  std::optional<Clock::time_point> reached_at;
  double v_cmd = 0.0, next_print = 0.0;
  double worst_err = std::fabs(target - start);
  std::optional<Clock::time_point> growing_since;
  auto next = Clock::now();
  while (!g_stop) {
    const double t = secondsSince(t0);
    if (auto c = mksReadEncoder(bus, id, milliseconds(8))) {
      pos = mks::countsToDeg(*c);
      last_rx = Clock::now();
    }
    if (secondsSince(last_rx) > 0.3) {return stop("엔코더 응답 끊김");}
    const double err = target - pos;
    if (std::fabs(pos - start) > std::fabs(target - start) + 30.0) {return stop("과이동");}
    // 방향 오류 감지: 오차가 시작보다 커진 상태가 0.3 s 지속
    if (std::fabs(err) > worst_err + 2.0) {
      if (!growing_since) {growing_since = Clock::now();}
      if (secondsSince(*growing_since) > 0.3) {return stop("오차 증가 (speed_sign 반대?)");}
    } else {
      growing_since.reset();
    }
    double v = std::clamp(kp * err, -vmax, vmax);
    if (std::fabs(err) < tol * 0.5) {v = 0.0;}
    v = std::clamp(v, v_cmd - acc / rate, v_cmd + acc / rate);
    v_cmd = v;
    long rpm = std::lround(v / 6.0);
    if (rpm == 0 && v != 0.0) {rpm = v > 0 ? 1 : -1;}
    rpm = std::clamp(rpm, -static_cast<long>(max_rpm), static_cast<long>(max_rpm));
    sendFrame(bus, mks::makeSpeed(id, speed_sign * static_cast<int>(rpm), 0));
    if (t >= next_print) {
      std::printf("  %5.2fs  pos=%9.2f deg  오차 %+8.2f  명령 %+7.1f deg/s (%+ld rpm)\n", t, pos, err, v, rpm);
      next_print += 0.2;
    }
    if (!reached_at && std::fabs(err) < tol) {
      reached_at = Clock::now();
      std::printf("도달: %.2f deg (%.2f s)\n", pos, t);
      if (hold_s <= 0) {break;}
    }
    if (reached_at && secondsSince(*reached_at) >= hold_s) {
      std::printf("유지 %.1f s 후: %.2f deg, 오차 %+.2f deg\n", hold_s, pos, target - pos);
      break;
    }
    if (!reached_at && t > timeout_s) {return stop("시간 초과");}
    next += dt;
    std::this_thread::sleep_until(next);
  }
  sendFrame(bus, mks::makeSpeed(id, 0, 0));
  return reached_at ? 0 : 2;
}

int cmdMks(SocketCan & bus, const Args & a)
{
  if (a.pos.size() < 3) {
    std::fprintf(stderr, "사용법: mks <id> <read|enable|disable|abs|rel|speed|stop|estop|zero|sweep|...> ...\n");
    return 1;
  }
  const uint16_t id = static_cast<uint16_t>(std::stoi(a.pos[1], nullptr, 0));
  const std::string sub = a.pos[2];
  const auto timeout = milliseconds(static_cast<int>(a.num("timeout", 100)));
  auto arg = [&](size_t i) -> double {
      if (a.pos.size() <= i) {throw std::runtime_error("인자 부족: mks " + sub);}
      return std::stod(a.pos[i]);
    };
  auto needYes = [&](const char * what) {
      if (!a.has("yes")) {
        std::fprintf(stderr, "%s 는 드라이버 설정(플래시)을 바꿉니다. 계속하려면 --yes 추가\n", what);
        return false;
      }
      return true;
    };

  if (sub == "read") {
    auto t_start = Clock::now();
    auto enc = mksReadEncoder(bus, id, timeout);
    const double latency_ms = secondsSince(t_start) * 1e3;
    if (!enc) {
      std::fprintf(stderr, "MKS id=%u 응답 없음 (ID/비트레이트/배선 확인)\n", id);
      return 1;
    }
    std::printf("MKS id=%u 엔코더 %lld count = %.2f deg (응답 %.2f ms)\n",
      id, static_cast<long long>(*enc), mks::countsToDeg(*enc), latency_ms);
    if (auto r = mksTransact(bus, mks::makeReadEncoderCarry(id), timeout)) {
      if (auto e = mks::parseEncoderCarry(*r)) {
        std::printf("  엔코더(0x30) carry=%d value=%u (한 바퀴 내 %.2f deg)\n",
          e->carry, e->value, e->value * 360.0 / mks::kCountsPerRev);
      }
    }
    if (auto r = mksTransact(bus, mks::makeReadSpeed(id), timeout)) {
      if (auto s = mks::parseSpeed(*r)) {std::printf("  속도 %d rpm\n", *s);}
    }
    if (auto r = mksTransact(bus, mks::makeQueryStatus(id), timeout)) {
      if (auto s = mks::parseStatus(*r, mks::Cmd::QueryStatus)) {
        std::printf("  상태 %u (%s)\n", *s, mks::queryStatusString(*s));
      }
    }
    if (auto r = mksTransact(bus, mks::makeReadProtection(id), timeout)) {
      if (auto s = mks::parseStatus(*r, mks::Cmd::ReadProtection)) {
        std::printf("  구속 보호 %s\n", *s ? "발생(release-stall 필요)" : "없음");
      }
    }
    return 0;
  }
  if (sub == "sweep") {
    return mksSweep(bus, id, a);
  }
  if (sub == "signcheck") {
    return mksSignCheck(bus, id, a);
  }
  if (sub == "vmove") {
    return mksVmove(bus, id, a);
  }
  if (sub == "step") {
    return mksStep(bus, id, a);
  }

  CanFrame f;
  mks::Cmd expect;
  if (sub == "enable" || sub == "disable") {
    f = mks::makeEnable(id, sub == "enable");
    expect = mks::Cmd::Enable;
  } else if (sub == "abs") {
    f = mks::makePosAbsAxis(id, static_cast<uint16_t>(a.num("rpm", 100)),
      static_cast<uint8_t>(a.num("acc", 50)), static_cast<int32_t>(std::lround(mks::degToCounts(arg(3)))));
    expect = mks::Cmd::PosAbsAxis;
  } else if (sub == "rel") {
    f = mks::makePosRelAxis(id, static_cast<uint16_t>(a.num("rpm", 100)),
      static_cast<uint8_t>(a.num("acc", 50)), static_cast<int32_t>(std::lround(mks::degToCounts(arg(3)))));
    expect = mks::Cmd::PosRelAxis;
  } else if (sub == "speed") {
    f = mks::makeSpeed(id, static_cast<int>(arg(3)), static_cast<uint8_t>(a.num("acc", 50)));
    expect = mks::Cmd::Speed;
  } else if (sub == "stop") {
    f = mks::makeSpeed(id, 0, static_cast<uint8_t>(a.num("acc", 50)));
    expect = mks::Cmd::Speed;
  } else if (sub == "estop") {
    f = mks::makeEmergencyStop(id);
    expect = mks::Cmd::EmergencyStop;
  } else if (sub == "zero") {
    f = mks::makeSetZero(id);
    expect = mks::Cmd::SetZero;
  } else if (sub == "release-stall") {
    f = mks::makeReleaseStall(id);
    expect = mks::Cmd::ReleaseStall;
  } else if (sub == "set-bitrate") {
    if (!needYes("set-bitrate")) {return 1;}
    const int kbps = static_cast<int>(arg(3));
    mks::Bitrate r;
    switch (kbps) {
      case 125: r = mks::Bitrate::k125; break;
      case 250: r = mks::Bitrate::k250; break;
      case 500: r = mks::Bitrate::k500; break;
      case 1000: r = mks::Bitrate::k1000; break;
      default: std::fprintf(stderr, "비트레이트: 125|250|500|1000\n"); return 1;
    }
    f = mks::makeSetCanBitrate(id, r);
    expect = mks::Cmd::SetCanBitrate;
  } else if (sub == "set-id") {
    if (!needYes("set-id")) {return 1;}
    f = mks::makeSetCanId(id, static_cast<uint16_t>(arg(3)));
    expect = mks::Cmd::SetCanId;
  } else if (sub == "set-response") {
    if (!needYes("set-response")) {return 1;}
    f = mks::makeSetResponse(id, arg(3) != 0, arg(4) != 0);
    expect = mks::Cmd::SetResponse;
  } else if (sub == "set-mode") {
    if (!needYes("set-mode")) {return 1;}
    f = mks::makeSetMode(id, static_cast<mks::WorkMode>(static_cast<int>(arg(3))));
    expect = mks::Cmd::SetMode;
  } else if (sub == "set-current") {
    if (!needYes("set-current")) {return 1;}
    f = mks::makeSetCurrent(id, static_cast<uint16_t>(arg(3)));
    expect = mks::Cmd::SetCurrent;
  } else {
    std::fprintf(stderr, "알 수 없는 mks 명령: %s\n", sub.c_str());
    return 1;
  }

  std::printf("송신: %s\n", toString(f).c_str());
  auto r = mksTransact(bus, f, timeout);
  if (!r) {
    std::printf("응답 없음 — 드라이버의 명령 응답(CanRsp)을 꺼 둔 경우 정상이며 명령은 수행됩니다.\n"
      "  확인: mks %u read\n", id);
    return 0;
  }
  if (auto s = mks::parseStatus(*r, expect)) {
    std::printf("응답 status=%u", *s);
    if (expect == mks::Cmd::PosAbsAxis || expect == mks::Cmd::PosRelAxis) {
      std::printf(" (%s)", mks::positionStatusString(*s));
    } else {
      std::printf(" (%s)", *s ? "성공" : "실패");
    }
    std::printf("\n");
  } else {
    std::printf("응답: %s  %s\n", toString(*r).c_str(), decodeFrame(*r).c_str());
  }
  return 0;
}

// ---------------------------------------------------------------- bustest
struct Stat
{
  size_t rx{0};
  size_t timeouts{0};
  double lat_sum_ms{0.0};
  double lat_max_ms{0.0};
  void reset() {*this = Stat{};}
};

int cmdBusTest(SocketCan & bus, const Args & a)
{
  const auto ak_ids = a.list("ak");
  const auto mks_ids = a.list("mks");
  const double rate = a.num("rate", 100);
  const double duration_s = a.num("duration", 10);
  const bool hold = a.has("hold");
  const double spd = a.num("spd", 10000);
  const double acc = a.num("acc", 30000);
  const std::string order = a.str("order", "driver");

  if (ak_ids.empty() && mks_ids.empty()) {
    std::fprintf(stderr, "사용법: bustest --ak 101,102,103 --mks 1,2,3 [--rate 100] [--duration 10] [--hold]\n");
    return 1;
  }

  // --hold: 현재 위치를 목표로 매 주기 명령 송신 (실제 제어 트래픽 재현)
  std::map<int, double> ak_hold;
  std::map<int, int64_t> mks_hold;
  if (hold) {
    for (int id : ak_ids) {
      auto fb = waitAkFeedback(bus, static_cast<uint8_t>(id), milliseconds(1000));
      if (!fb) {std::fprintf(stderr, "AK id=%d 피드백 없음 → 중단\n", id); return 1;}
      ak_hold[id] = fb->position_deg;
    }
    for (int id : mks_ids) {
      auto c = mksReadEncoder(bus, static_cast<uint16_t>(id), milliseconds(100));
      if (!c) {std::fprintf(stderr, "MKS id=%d 응답 없음 → 중단\n", id); return 1;}
      mks_hold[id] = *c;
    }
  }

  std::map<int, Stat> ak_win, ak_tot, mks_win, mks_tot;
  std::map<int, Clock::time_point> mks_sent;
  std::map<int, bool> mks_pending;
  size_t err_frames = 0, send_fail = 0, other_rx = 0;

  const auto dt = std::chrono::duration_cast<Clock::duration>(duration<double>(1.0 / rate));
  const auto t0 = Clock::now();
  auto next = t0;
  auto win_start = t0;
  size_t cycles = 0;

  std::printf("버스 테스트: %g Hz, %g s, hold=%s, MKS 송신 순서=%s (Ctrl+C 중단)\n",
    rate, duration_s, hold ? "on" : "off", order.c_str());
  std::printf("주의: AK는 업로드 주기로 송신하는 피드백을 수동 계수, MKS는 매 주기 0x31 폴링\n");

  auto handle = [&](const CanFrame & f) {
      if (f.error) {++err_frames; return false;}
      if (auto fb = ak::servo::parseFeedback(f)) {
        if (ak_win.count(fb->driver_id) || std::count(ak_ids.begin(), ak_ids.end(), fb->driver_id)) {
          ++ak_win[fb->driver_id].rx;
          ++ak_tot[fb->driver_id].rx;
          if (fb->error) {
            std::fprintf(stderr, "  AK id=%u 에러 %u(%s)\n", fb->driver_id, fb->error, ak::servo::errorString(fb->error));
          }
          return false;
        }
      }
      if (!f.extended && mks::parseEncoderAddition(f)) {
        const int id = static_cast<int>(f.id);
        if (mks_pending[id]) {
          const double ms = duration<double, std::milli>(Clock::now() - mks_sent[id]).count();
          for (auto * s : {&mks_win[id], &mks_tot[id]}) {
            ++s->rx;
            s->lat_sum_ms += ms;
            s->lat_max_ms = std::max(s->lat_max_ms, ms);
          }
          mks_pending[id] = false;
        }
        return false;
      }
      ++other_rx;
      return false;
    };

  while (!g_stop && secondsSince(t0) < duration_s) {
    ++cycles;
    for (int id : ak_ids) {
      if (hold && !sendFrame(bus, ak::servo::makePositionSpeed(static_cast<uint8_t>(id), ak_hold[id], spd, acc))) {
        ++send_fail;
      }
    }
    // MKS 송신 순서:
    //  driver(기본): 모든 MKS 위치 명령 → 모든 MKS 읽기 (ros2_control 드라이버와 같은 순서)
    //  pair: MKS마다 위치 명령 직후 바로 읽기 (이전 bustest 방식)
    //  read_first: 모든 읽기 → 모든 위치 명령
    auto send_hold = [&](int id) {
        if (hold && !sendFrame(bus, mks::makePosAbsAxis(static_cast<uint16_t>(id), 100, 0,
          static_cast<int32_t>(mks_hold[id]))))
        {
          ++send_fail;
        }
      };
    auto send_read = [&](int id) {
        if (sendFrame(bus, mks::makeReadEncoderAddition(static_cast<uint16_t>(id)))) {
          mks_sent[id] = Clock::now();
          mks_pending[id] = true;
        } else {
          ++send_fail;
        }
      };
    if (order == "pair") {
      for (int id : mks_ids) {send_hold(id); send_read(id);}
    } else if (order == "read_first") {
      for (int id : mks_ids) {send_read(id);}
      for (int id : mks_ids) {send_hold(id);}
    } else {
      for (int id : mks_ids) {send_hold(id);}
      for (int id : mks_ids) {send_read(id);}
    }
    next += dt;
    receiveUntil(bus, next, handle);
    for (int id : mks_ids) {
      if (mks_pending[id]) {
        ++mks_win[id].timeouts;
        ++mks_tot[id].timeouts;
        mks_pending[id] = false;
      }
    }

    const double win = secondsSince(win_start);
    if (win >= 1.0) {
      std::printf("[%5.1fs]", secondsSince(t0));
      for (int id : ak_ids) {std::printf("  AK%d %.0fHz", id, ak_win[id].rx / win);}
      for (int id : mks_ids) {
        auto & s = mks_win[id];
        std::printf("  MKS%d %.0fHz lat %.2f/%.2fms to=%zu", id, s.rx / win,
          s.rx ? s.lat_sum_ms / s.rx : 0.0, s.lat_max_ms, s.timeouts);
      }
      std::printf("  err=%zu sendfail=%zu\n", err_frames, send_fail);
      std::fflush(stdout);
      for (auto & kv : ak_win) {kv.second.reset();}
      for (auto & kv : mks_win) {kv.second.reset();}
      win_start = Clock::now();
    }
  }

  const double total = secondsSince(t0);
  std::printf("\n===== 결과 (%.1f s, %zu 주기, 실제 %.1f Hz) =====\n", total, cycles, cycles / total);
  for (int id : ak_ids) {
    std::printf("AK  id=%3d  피드백 %.1f Hz\n", id, ak_tot[id].rx / total);
  }
  for (int id : mks_ids) {
    auto & s = mks_tot[id];
    std::printf("MKS id=%3d  응답 %zu/%zu (%.1f%%)  지연 평균 %.2f ms  최대 %.2f ms  타임아웃 %zu\n",
      id, s.rx, cycles, 100.0 * s.rx / std::max<size_t>(cycles, 1),
      s.rx ? s.lat_sum_ms / s.rx : 0.0, s.lat_max_ms, s.timeouts);
  }
  std::printf("에러 프레임 %zu, 송신 실패 %zu, 기타 수신 %zu\n", err_frames, send_fail, other_rx);
  return 0;
}

void printUsage()
{
  std::printf(R"(gc_motor_cli — GC 6축 로봇팔 Phase 0 모터/버스 테스트 도구

사용법: gc_motor_cli [-i can0] <명령> ...

  monitor                                   모든 프레임 수신·해석 출력

  ak <id> status [--count N]                Servo 모드 피드백 출력
  ak <id> pos <deg>                         위치 루프 (mode 4)
  ak <id> posspd <deg> [--spd erpm] [--acc erpm/s2]   위치-속도 루프 (mode 6), 1회 송신
                                            ⚠️ 모터 timeout(1 s) 안에 도달 못 하면 멈춤 → 큰 이동은 move 사용
  ak <id> move <deg> [--spd 3000] [--acc 10000] [--hold s] [--observe s]
                                            도달할 때까지 100 Hz로 계속 송신, 이후 유지/송신 중단 관찰
  ak <id> rpm <erpm>                        속도 루프
  ak <id> current <A> | brake <A>           전류 / 브레이크 전류
  ak <id> release                           전류 0 (토크 해제 — 중력 부하 주의!)
  ak <id> origin [temp|default|perm --yes]  원점 설정
  ak <id> vmove <deg> [--kp 8] [--vmax 60] [--acc 240] [--hold s]   속도 루프 + PC 위치 루프 (Single 모드에서 360° 경계 통과 가능)
  ak <id> comm <cmd> [byte...] --yes        실험: UART COMM 명령을 CAN 패킷 8로 전달 (예: 92 멀티턴 후보)
  ak <id> sweep <amp_deg> <period_s> [--cycles 3] [--rate 100] [--spd] [--acc] [--lookahead s] [--csv f]

  mks <id> read                             엔코더/속도/상태/보호 조회 + 응답시간
  mks <id> enable | disable
  mks <id> abs <deg> [--rpm 100] [--acc 50] 절대 위치 (모터축 deg, 0xF5)
  mks <id> rel <deg> [--rpm 100] [--acc 50] 상대 위치 (0xF4)
  mks <id> speed <rpm> [--acc 50] | stop [--acc 50] | estop
  mks <id> zero | release-stall
  mks <id> vmove <deg> --speed_sign ±1 [--kp 8] [--vmax 360] [--hold s]   0xF6 + PC 위치 루프 (ROS 속도 제어와 동일)
  mks <id> signcheck [--deg 10] [--rpm 30] [--speed_rpm 5]  위치·속도 명령과 엔코더 부호 확인 (원위치 복귀)
  mks <id> step <deg> [--rpm 60] [--acc 50] [--duration 2] [--csv f]
                                            계단 응답: 오버슈트·정착 시간·정상 오차 측정 후 원위치
  mks <id> sweep <amp_deg> <period_s> [--mode pos|speed] [--rpm 300] [--acc 0] [--kp 5] [--rate 100] [--csv f]
  mks <id> set-bitrate <125|250|500|1000> --yes
  mks <id> set-id <new_id> --yes
  mks <id> set-response <respond 0|1> <active 0|1> --yes
  mks <id> set-mode <0-5> --yes             (5 = SR_vFOC)
  mks <id> set-current <mA> --yes

  bustest --ak 101,102,103 --mks 1,2,3 [--rate 100] [--duration 10] [--hold] [--order driver|pair|read_first]
                                            혼합 버스 응답률/지연 측정
                                            --hold: 현재 위치 유지 명령을 매 주기 송신

공통 옵션: -i/--iface <can0>   --timeout <ms>
)");
}

}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  try {
    a = parseArgs(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
  if (a.has("help") || a.pos.empty()) {
    printUsage();
    return a.pos.empty() && !a.has("help") ? 1 : 0;
  }

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  SocketCan bus;
  std::string err;
  const std::string iface = a.str("iface", "can0");
  if (!bus.open(iface, true, &err)) {
    std::fprintf(stderr, "%s 열기 실패: %s\n", iface.c_str(), err.c_str());
    std::fprintf(stderr, "  sudo ip link set %s up type can bitrate 1000000\n", iface.c_str());
    return 1;
  }

  try {
    const std::string cmd = a.pos[0];
    if (cmd == "monitor") {return cmdMonitor(bus);}
    if (cmd == "ak") {return cmdAk(bus, a);}
    if (cmd == "mks") {return cmdMks(bus, a);}
    if (cmd == "bustest") {return cmdBusTest(bus, a);}
    std::fprintf(stderr, "알 수 없는 명령: %s (--help)\n", cmd.c_str());
    return 1;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "오류: %s\n", e.what());
    return 1;
  }
}
