#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>

namespace gc_arm
{

/// 관절 제어 방식 (AK·MKS 공통)
enum class ControlMode
{
  /// 모터 자체 위치 명령. AK: 위치-속도 루프(mode 6, Multi-turn 필요), MKS: 0xF5 절대위치(연속 송신 시 끊김)
  Position,
  /// 모터 속도 명령 + 드라이버(PC) 위치 루프. AK: mode 3, MKS: 0xF6
  Velocity,
};

enum class ActuatorType
{
  Mock,     ///< 하드웨어 없음: 명령을 그대로 상태로 반영
  AkServo,  ///< CubeMars AK, Servo 모드 (위치-속도 루프)
  Mks,      ///< MKS SERVO42D/57D, SR_vFOC + 0xF5 절대위치
};

/// 관절 하나의 설정. 관절 좌표 정의:
///   q_joint = direction × θ_actuator / ratio + offset
/// θ_actuator: AK = 액추에이터 출력축 각도(내장 감속 이후), MKS = 모터축 각도 [rad]
struct JointConfig
{
  std::string name;
  ActuatorType type{ActuatorType::Mock};
  uint16_t can_id{0};

  double ratio{1.0};        ///< 외부 감속비 (액추에이터 회전 / 관절 회전)
  double direction{1.0};    ///< +1 또는 -1
  double offset{0.0};       ///< [rad]

  double min_position{-std::numeric_limits<double>::infinity()};  ///< [rad] 명령 클램프
  double max_position{std::numeric_limits<double>::infinity()};
  double max_velocity{1.0};      ///< [rad/s] 관절 속도 상한 (모터 속도 제한 계산)
  double velocity_margin{1.5};   ///< 속도 명령 대비 모터 속도 제한 배율
  double min_velocity_fraction{0.2};  ///< 속도 제한 하한 = max_velocity × 이 값
  double catchup_gain{2.0};      ///< [1/s] 위치 오차 비례 속도 제한 증가분
  /// [s] 명령 앞당김: 보내는 목표 = 위치 명령 + 속도 명령 × lookahead.
  /// 모터의 추종 지연을 상쇄 (gc_motor_cli sweep의 '지연' 값 참고). 0 = 사용 안 함
  double command_lookahead{0.0};

  // 제어 방식 (AK·MKS 공통)
  /// Velocity: 속도 = 속도 명령 + velocity_kp × 위치 오차 (관절 기준), max_velocity·velocity_accel로 제한.
  ///  AK는 Multi-turn 설정 불필요(92 Multi 전환 명령은 모터를 고속 회전시킴 — 실기 확인),
  ///  MKS는 0xF5 연속 송신 시의 "가다 서다" 끊김이 없음
  ControlMode control{ControlMode::Position};
  double velocity_kp{8.0};      ///< [1/s] 위치 오차 → 속도 이득
  double velocity_accel{6.0};   ///< [rad/s²] 관절 속도 명령 변화율 상한
  double velocity_deadband{0.0015};  ///< [rad] 속도 명령 없이 오차가 이 이내면 속도 0 (떨림 방지)

  // CubeMars AK
  double ak_pole_pairs{14.0};       ///< 극쌍수 (상위 프로그램/데이터시트로 확인)
  double ak_internal_ratio{36.0};   ///< 내장 감속비 (AK45-36: 36, AK45-10: 10)
  double ak_accel_erpm_s2{30000.0}; ///< 위치-속도 모드 가속도 제한
  double ak_torque_constant{0.0};   ///< 출력축 기준 [Nm/A], 0 = 미설정(effort 0 보고)
  /// 전원 투입 시 관절이 놓여 있는 기준 자세 [rad].
  /// AK는 전원 재투입 후 출력축 한 바퀴(0~360°) 내 위치만 유지하므로, activate 시
  /// 이 값에 가장 가까운 회전수(360° 배수)를 선택한다. 실제 자세가 기준에서
  /// ±180°/ratio 이내여야 올바르게 결정된다. 미설정이면 보정 없음(피드백 값 그대로).
  std::optional<double> startup_reference;
  /// true(기본): 피드백이 360°에서 되돌아가면(= 모터가 Single-turn 모드) 오류로 정지.
  /// AK는 Multi-turn 설정이 전원 재투입 시 유지되지 않음(실기 확인) → Single 모드에서는 0/360 경계를
  /// 넘는 위치 명령이 반대 방향(긴 쪽)으로 실행되므로 위험. 한 바퀴 안에서만 쓰는 시험에서만 false
  bool ak_require_multi_turn{true};
  // MKS
  uint16_t mks_max_rpm{1000};  ///< 모터축 최대 rpm (≤ 3000)
  uint8_t mks_acc{0};          ///< 0xF5 가속도 파라미터 (0 = 가감속 없음)
  /// 엔코더(0x31) 부호를 위치 명령(0xF4/0xF5) 좌표에 맞추는 계수 (+1 / -1).
  /// 실측: 드라이버 Dir 설정에 따라 명령과 엔코더 부호가 반대일 수 있음 → gc_motor_cli mks <id> signcheck
  int mks_encoder_sign{1};
  /// 속도 명령(0xF6) +rpm일 때 엔코더(0x31 원시값)가 증가하면 +1, 감소하면 -1.
  /// 실측 J1: +rpm → 엔코더 감소(-1). gc_motor_cli mks <id> signcheck가 함께 출력. Velocity 제어에 필수
  int mks_speed_sign{1};
  double velocity_filter{0.3}; ///< 위치 미분 속도 1차 저역통과 계수 (0~1)

  // 안전
  double feedback_timeout{0.1};  ///< [s] 이 시간 동안 피드백 없으면 오류
  double max_temperature{80.0};  ///< [°C] AK 온도 상한
};

/// 문자열 파라미터 맵(URDF <param>)에서 설정 생성. 잘못된 값이면 std::invalid_argument
///
/// 키: type(mock|ak_servo|mks), can_id, ratio, direction, offset, min_position, max_position,
///     max_velocity, velocity_margin, min_velocity_fraction, catchup_gain, command_lookahead,
///     ak_pole_pairs, ak_internal_ratio, ak_accel, ak_torque_constant, startup_reference, ak_require_multi_turn,
///     control(position|velocity), velocity_kp, velocity_accel, velocity_deadband,
///     mks_max_rpm, mks_acc, mks_encoder_sign, mks_speed_sign, velocity_filter, feedback_timeout, max_temperature
JointConfig parseJointConfig(const std::string & name, const std::map<std::string, std::string> & params);

const char * toString(ActuatorType type);
const char * toString(ControlMode control);

}  // namespace gc_arm
