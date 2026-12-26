/*
 * SAE360API-12DN-XY 앱솔루트 엔코더 PWM 출력 읽기 예제 (Arduino Uno / Nano, ATmega328P)
 *
 * 원리
 *   엔코더는 한 회전(0~360°)을 PWM 듀티비로 출력한다. 주기(T)와 High 시간(t_high)을 재서
 *   duty = t_high / T 로 각도를 계산한다. 주기 대비 비율을 쓰므로 엔코더 내부 발진기의
 *   주파수 오차(보통 ±5~10%)가 상쇄된다.
 *
 * 측정 방식
 *   micros()는 4 µs 분해능이라 1 kHz PWM에서 약 250단계(8비트)밖에 안 나온다.
 *   12비트(4096단계)를 살리려고 Timer1 입력 캡처(ICP1 = D8 핀)를 분주 없이(16 MHz, 62.5 ns) 쓰고,
 *   오버플로를 세어 32비트 타임스탬프로 확장한다 → 낮은 PWM 주파수(수십 Hz)도 측정 가능.
 *
 * 배선
 *   엔코더 PWM 출력  → D8 (ICP1, 고정. 다른 핀 불가)
 *   엔코더 GND       → Arduino GND (공통 접지 필수)
 *   엔코더 전원      → 데이터시트의 전원 범위에 맞게 (12-24 V 제품이면 외부 전원)
 *   ※ 출력이 NPN 오픈 컬렉터이거나 5 V보다 높은 전압이면 D8에 직접 연결하지 말 것.
 *     오픈 컬렉터: D8–5V 사이 풀업(1~4.7 kΩ, 내부 풀업은 약해서 엣지가 느려짐).
 *     전압 출력(12/24 V): 분압 저항이나 포토커플러로 5 V 이하로 변환.
 *     NPN 출력은 논리가 반전될 수 있음 → INVERT_SIGNAL 설정.
 *
 * 데이터시트에서 확인해 아래 "엔코더 설정"을 맞출 것
 *   - PWM 프레임: 듀티 0~100%를 그대로 쓰는지, 앞뒤에 고정 구간(헤더/테일)이 있는지
 *     (예: 일부 12비트 PWM 센서는 4119 클럭 = 시작 12 + 데이터 4096 + 끝 11 구조)
 *   - 회전 방향(CW 증가인지)
 *   데이터시트가 없으면 CALIBRATE 모드로 한 바퀴 돌려 최소/최대 듀티를 실측해 넣으면 된다.
 *
 * 시리얼(115200) 명령
 *   z : 현재 위치를 0°로 설정     r : 영점 해제
 *   c : 보정 모드 토글 (듀티 최소/최대 기록)
 */

#include <Arduino.h>

// ======================= 엔코더 설정 =======================
const uint16_t ENC_RESOLUTION     = 4096;   // 12비트
// PWM 프레임 구조 (클럭 단위). 0~100% 순수 듀티면 FRAME=4096, HIGH_OFFSET=0, DATA=4096.
const float    PWM_FRAME_CLOCKS   = 4096.0f; // 한 주기 전체 클럭 수
const float    PWM_HIGH_OFFSET    = 0.0f;    // 위치 0일 때 High 클럭 수(헤더)
const float    PWM_DATA_CLOCKS    = 4096.0f; // 위치 0~4095에 해당하는 클럭 수
const bool     INVERT_SIGNAL      = false;   // NPN 출력 등으로 논리가 반전되면 true
const bool     REVERSE_DIRECTION  = false;   // 회전 방향 반전
const uint32_t SIGNAL_TIMEOUT_US  = 50000;   // 이 시간 동안 엣지가 없으면 신호 없음
const uint8_t  AVG_SAMPLES        = 8;       // 이동 평균 샘플 수 (1이면 평균 없음)
const uint16_t PRINT_PERIOD_MS    = 100;
// ===========================================================

const uint8_t PWM_PIN = 8;                   // ICP1
const float   TICK_US = 1.0f / 16.0f;        // 16 MHz, 분주 1 → 62.5 ns

volatile uint16_t ovfCount = 0;
volatile uint32_t lastRise = 0;              // "주기 시작" 엣지 타임스탬프
volatile uint32_t highTicks = 0;             // 직전 High 구간 길이
volatile uint32_t isrPeriod = 0, isrHigh = 0;
volatile bool     sampleReady = false;
volatile bool     haveRise = false, haveHigh = false;
volatile uint32_t lastEdgeMs = 0;

// 주기 시작 엣지: 정논리면 상승, 반전이면 하강
static inline void armStartEdge() { if (INVERT_SIGNAL) TCCR1B &= ~_BV(ICES1); else TCCR1B |= _BV(ICES1); }
static inline void armEndEdge()   { if (INVERT_SIGNAL) TCCR1B |= _BV(ICES1);  else TCCR1B &= ~_BV(ICES1); }
static inline bool startEdgeArmed() { return ((TCCR1B & _BV(ICES1)) != 0) != INVERT_SIGNAL; }

ISR(TIMER1_OVF_vect) { ovfCount++; }

ISR(TIMER1_CAPT_vect) {
  uint16_t icr = ICR1;
  uint16_t ovf = ovfCount;
  // 캡처 직전에 오버플로가 났는데 OVF ISR이 아직 안 돈 경우 보정
  if ((TIFR1 & _BV(TOV1)) && icr < 0x8000) ovf++;
  uint32_t t = ((uint32_t)ovf << 16) | icr;

  if (startEdgeArmed()) {
    // 주기 시작 엣지: 직전 주기(lastRise ~ t)와 그 안의 High 시간이 한 쌍
    if (haveRise && haveHigh) {
      isrPeriod = t - lastRise;
      isrHigh   = highTicks;
      sampleReady = true;
    }
    lastRise = t;
    haveRise = true;
    haveHigh = false;
    armEndEdge();
  } else {
    if (haveRise) { highTicks = t - lastRise; haveHigh = true; }
    armStartEdge();
  }
  TIFR1 = _BV(ICF1);   // 엣지 방향 변경 후 잘못 세워진 캡처 플래그 제거 (데이터시트 권장)
  lastEdgeMs = millis();
}

void setupTimer1Capture() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(ICNC1) | _BV(CS10);   // 노이즈 캔슬러(4클럭 필터) + 분주 1
  armStartEdge();
  TCNT1 = 0;
  TIFR1 = _BV(ICF1) | _BV(TOV1);
  TIMSK1 = _BV(ICIE1) | _BV(TOIE1);
  interrupts();
}

// ---------- 각도 계산 ----------
float zeroOffsetDeg = 0.0f;
bool  calibrating = false;
float calMinDuty = 1.0f, calMaxDuty = 0.0f;

// 원형 평균 (359°↔0° 경계에서 평균이 180°로 튀지 않도록 sin/cos로 평균)
float avgSin[AVG_SAMPLES], avgCos[AVG_SAMPLES];
uint8_t avgIdx = 0, avgFill = 0;

float dutyToCount(float duty) {
  float clocks = duty * PWM_FRAME_CLOCKS - PWM_HIGH_OFFSET;
  float count = clocks * (ENC_RESOLUTION / PWM_DATA_CLOCKS);
  if (count < 0) count = 0;
  if (count > ENC_RESOLUTION - 1) count = ENC_RESOLUTION - 1;
  return count;
}

float wrap360(float deg) {
  while (deg < 0) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

void setup() {
  Serial.begin(115200);
  pinMode(PWM_PIN, INPUT);           // 외부 풀업/레벨 변환 사용 (상단 배선 참고)
  setupTimer1Capture();
  Serial.println(F("SAE360 PWM reader. cmd: z=zero, r=reset zero, c=calibrate"));
}

void handleSerial(float rawDeg) {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'z') { zeroOffsetDeg = rawDeg; Serial.println(F("# zero set")); }
    else if (ch == 'r') { zeroOffsetDeg = 0; Serial.println(F("# zero cleared")); }
    else if (ch == 'c') {
      calibrating = !calibrating;
      if (calibrating) { calMinDuty = 1.0f; calMaxDuty = 0.0f;
        Serial.println(F("# calibrate: rotate slowly >1 turn, then press c")); }
      else { Serial.print(F("# duty min=")); Serial.print(calMinDuty * 100, 3);
             Serial.print(F("% max="));     Serial.print(calMaxDuty * 100, 3);
             Serial.println(F("%  -> HIGH_OFFSET=min*FRAME, DATA=(max-min)*FRAME")); }
    }
  }
}

void loop() {
  static float rawDeg = 0, freqHz = 0, duty = 0, count = 0;
  static bool valid = false;

  // ISR 결과 복사 (32비트 값은 원자적으로 읽히지 않으므로 인터럽트 잠깐 차단)
  uint32_t period = 0, high = 0, edgeMs;
  bool got = false;
  noInterrupts();
  if (sampleReady) { period = isrPeriod; high = isrHigh; sampleReady = false; got = true; }
  edgeMs = lastEdgeMs;
  interrupts();

  if (got && period > 0 && high <= period) {
    duty   = (float)high / (float)period;
    freqHz = 1e6f / (period * TICK_US);
    count  = dutyToCount(duty);
    float deg = count * (360.0f / ENC_RESOLUTION);
    if (REVERSE_DIRECTION) deg = wrap360(360.0f - deg);

    float rad = deg * DEG_TO_RAD;
    avgSin[avgIdx] = sin(rad);
    avgCos[avgIdx] = cos(rad);
    avgIdx = (avgIdx + 1) % AVG_SAMPLES;
    if (avgFill < AVG_SAMPLES) avgFill++;
    float s = 0, c = 0;
    for (uint8_t i = 0; i < avgFill; i++) { s += avgSin[i]; c += avgCos[i]; }
    rawDeg = wrap360(atan2(s, c) * RAD_TO_DEG);
    valid = true;

    if (calibrating) {
      if (duty < calMinDuty) calMinDuty = duty;
      if (duty > calMaxDuty) calMaxDuty = duty;
    }
  }

  // 신호 끊김 감지 (듀티 0%/100%로 고정된 경우도 엣지가 없으므로 여기서 걸림)
  bool lost = (millis() - edgeMs) * 1000UL > SIGNAL_TIMEOUT_US;
  if (lost) { valid = false; avgFill = 0; }

  handleSerial(rawDeg);

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= PRINT_PERIOD_MS) {
    lastPrint = millis();
    if (!valid) {
      Serial.print(F("NO SIGNAL (pin="));
      Serial.print(digitalRead(PWM_PIN) ? F("HIGH") : F("LOW"));
      Serial.println(F(") - check wiring/pull-up/power"));
      return;
    }
    Serial.print(F("angle="));   Serial.print(wrap360(rawDeg - zeroOffsetDeg), 2);
    Serial.print(F(" deg raw="));Serial.print(rawDeg, 2);
    Serial.print(F(" count="));  Serial.print((uint16_t)(count + 0.5f));
    Serial.print(F(" duty="));   Serial.print(duty * 100, 3);
    Serial.print(F("% freq="));  Serial.print(freqHz, 1);
    Serial.println(F("Hz"));
  }
}
