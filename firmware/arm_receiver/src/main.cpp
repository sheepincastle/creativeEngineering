/**
 * @file main.cpp
 * @brief 팔 구동부 통합 제어기 (Unified Forearm Actuator) - Arduino Uno + 확장 보드
 * @details 1. Arduino Uno + 센서 확장 보드에서 서보모터(D9, D10), 플렉스 센서(A0, A1),
 *             FSR 압력 센서(A2, A3), 진행/잠금 버튼(D2)을 직접 처리
 *          2. 아크코사인(arccos) LUT 제거: 반드시 캘리브레이션 완료된 1:1:1 양방향 LUT로만 구동
 *          3. 부팅 직후 진행 순서:
 *             (a) 모든 서보 0° 지정 -> (b) 영점 저장 대기 -> (c) 버튼(D2)/웹 + 1초 후 FSR/플렉스 영점 저장
 *             -> (d) 2번 모터 한계 탐색 대기 -> (e) 1초 후 0.5초/1° 양방향(0->max->0) 스윕
 *             -> (f) 1번 모터 한계 탐색 대기 -> (g) 1초 후 동일 스윕
 *             -> (h) 1번 FSR 캘리브레이션 대기 -> (i) 1초 후 t=0~t_0 측정 및 1:1:1 LUT 생성(EEPROM 저장)
 *             -> (j) 2번 FSR 캘리브레이션 대기 -> (k) 1초 후 동일 진행(EEPROM 저장)
 *             -> (l) 실행 대기 -> (m) 버튼(D2)/웹 입력 시 1:1:1 양방향 LUT 기반 구동 시작
 *          4. FSR은 항상 짧은 시간 내 다중 샘플링 기하평균(Geometric Mean)으로 측정
 *          5. USB Web Serial(@JSON:) 양방향 제어 지원 (Wi-Fi 코드는 Uno 전환으로 주석 처리)
 */

#include <Arduino.h>
#include <avr/eeprom.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// [UNO 전환: Wi-Fi / WebServer / LittleFS / NVS / ArduinoJson / ESP32Servo 비활성화]
// #include <ArduinoJson.h>
// #include <ESP32Servo.h>
// #include <ESPAsyncWebServer.h>
// #include <LittleFS.h>
// #include <Preferences.h>
// #include <WiFi.h>
// SET_LOOP_TASK_STACK_SIZE(16384);

#include "lut_calibrator.h"
#include "protocol.h"
#include "uno_servo.h"

// 핀 정의 (Arduino Uno + 센서 확장 보드 기준)
#define SERVO_PIN_1 9              // 1번 서보모터 신호 핀 (D9, Timer1 OC1A - 바깥쪽 1, 2번 마디)
#define SERVO_PIN_2 10             // 2번 서보모터 신호 핀 (D10, Timer1 OC1B - 손날 쪽 3번 마디)
#define FLEX_PIN_1 A0              // 1번 플렉스 센서 핀 (A0, 20kΩ 풀다운)
#define FLEX_PIN_2 A1              // 2번 플렉스 센서 핀 (A1, 20kΩ 풀다운)
#define FSR_PIN_1 A2               // 1번 FSR 센서 핀 (A2, 1kΩ 풀다운)
#define FSR_PIN_2 A3               // 2번 FSR 센서 핀 (A3, 1kΩ 풀다운)
#define BOOT_BTN_PIN 2             // 단계 진행/일시정지 버튼 (D2, Active LOW, 내부 풀업)
#define STATUS_LED_PIN LED_BUILTIN // 상태 표시용 내장 LED (D13)

static_assert(SERVO_PIN_1 == 9 || SERVO_PIN_1 == 10, "UnoServo requires D9 or D10");
#if NUM_MOTORS >= 2
static_assert(SERVO_PIN_2 == 9 || SERVO_PIN_2 == 10, "UnoServo requires D9 or D10");
static_assert(SERVO_PIN_1 != SERVO_PIN_2, "Servo pins must be distinct");
#endif

#if NUM_MOTORS >= 2
const uint8_t SERVO_PINS[NUM_MOTORS] = {SERVO_PIN_1, SERVO_PIN_2};
const uint8_t FLEX_PINS[NUM_MOTORS] = {FLEX_PIN_1, FLEX_PIN_2};
const uint8_t FSR_PINS[NUM_MOTORS] = {FSR_PIN_1, FSR_PIN_2};
#else
const uint8_t SERVO_PINS[NUM_MOTORS] = {SERVO_PIN_1};
const uint8_t FLEX_PINS[NUM_MOTORS] = {FLEX_PIN_1};
const uint8_t FSR_PINS[NUM_MOTORS] = {FSR_PIN_1};
#endif

// Arduino constrain() 매크로의 다중 평가(expf/roundf 2~3회 실행) 방지를 위한 단일 평가 헬퍼
#ifdef constrain
#undef constrain
#endif
static inline int32_t clampI32(int32_t v, int32_t lo, int32_t hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}
static inline float clampF32(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}
#define constrain(v, lo, hi) clampI32((int32_t)(v), (int32_t)(lo), (int32_t)(hi))
// 서보 펄스 폭 설정 (PDI-6221MG: 500us ~ 2500us)
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// 제어 주기 및 캘리브레이션 상수 (Arduino Uno 10-bit ADC & 16MHz 기준)
#define CONTROL_INTERVAL_MS 20        // 서보 제어 루프 주기 (20ms, 50Hz)
#define FSR_GEO_SAMPLES 8             // 기하평균 계산용 단시간 다중 샘플링 횟수 (<1ms)
#define ZERO_SAMPLE_COUNT 40          // 영점 측정 반복 횟수 (40 * 10ms = 0.4초)
#define FSR_CALIB_BASE_MS 20          // FSR 캘리브레이션 기본 샘플링 주기 (20ms, 장시간 시 자동 2배 간벌)
#define FSR_START_THRESH 7            // FSR 증가 시작(t=0) 판정 임계값 (10-bit 환산)
#define FSR_RUNTIME_DEADZONE 4        // 실행 시 영점 부근 미세 노이즈 차단 데드존 (10-bit 환산)
#define FSR_DIR_HYSTERESIS 5          // 상승/하강 방향 전환 히스테리시스 (10-bit 환산)
#define CALIB_BOOT_DELAY_MS 1000      // 버튼/웹 확인 후 1초 뒤 캘리브레이션 시작
#define USB_CLIENT_TIMEOUT_MS 8000    // USB 웹 시리얼 연결 유지 타임아웃 (8초)
#define DEFAULT_STALL_PROTECT_MS 5000 // 과부하 지속 허용 기본 시간 (5초)
#define DEFAULT_STALL_CUTOFF 150      // 과부하 감지 커트라인 기본 요구치 (150도)
#define DEFAULT_STALL_SAFE_HOLD 140   // 과부하 시 안전 유지 기본 요구치 (140도)
#define BTN_DEBOUNCE_MS 250           // 버튼 채터링 방지 디바운스 시간 (250ms)
#define BTN_LONG_PRESS_MS 1500        // D2 1.5초 이상 길게 누름: 저장된 EEPROM LUT 실행 대기 점프
#define SERVO_RETURN_STEP_DEG 20      // 0° 복귀 시 1회 점진 감소 각도 (20°)
#define SERVO_RETURN_STEP_MS 80       // 20° 점진 복귀 스텝 간격 (80ms)
#define SERVO_ZERO_SETTLE_MS 100      // 0° 도달 후 최종 안정화 대기 시간 (100ms)
#define TELEMETRY_INTERVAL_MS 100     // USB 웹 시리얼 실시간 데이터 전송 주기 (10Hz)

// EEPROM 주소 맵 (총 1,024 Bytes 중 429 Bytes 사용)
#define EEPROM_CFG_ADDR 0
#define EEPROM_CFG_MAGIC 0x3646U // '6F'
#define EEPROM_CFG_VERSION 5
#define EEPROM_M1_ADDR 64
#define EEPROM_M2_ADDR 256

struct ConfigEepromRecord {
  uint16_t magic;
  uint8_t version;
  uint8_t stall_cutoff_demand;
  uint8_t stall_safe_demand;
  uint8_t reserved;
  uint32_t stall_protect_ms;
  float ema_alpha;
  float max_step_alpha;
  float exp_curve_k;
  float coupling_gamma;
  uint16_t fsr_zero[2];
  uint16_t crc16;
};

static_assert(sizeof(ConfigEepromRecord) <= EEPROM_M1_ADDR, "ConfigEepromRecord overlaps Motor 1 EEPROM");
static_assert(EEPROM_M1_ADDR + sizeof(MotorPersistBlock) <= EEPROM_M2_ADDR, "Motor 1 EEPROM overlaps Motor 2");
static_assert(EEPROM_M2_ADDR + sizeof(MotorPersistBlock) <= 1024, "EEPROM layout exceeds Uno 1KB limit");

// 시스템 상태 머신 (부팅 후 6단계 순차 진행 흐름)
enum SystemState : uint8_t {
  STATE_WAIT_ZERO = 0,     // b. FSR, 플렉스 센서 영점 저장 대기
  STATE_WAIT_M2_SWEEP = 1, // d. 2번 모터 한계 탐색 대기
  STATE_WAIT_M1_SWEEP = 2, // f. 1번 모터 한계 탐색 대기
  STATE_WAIT_FSR1 = 3,     // h. 1번 FSR 캘리브레이션 대기
  STATE_WAIT_FSR2 = 4,     // j. 2번 FSR 캘리브레이션 대기
  STATE_WAIT_RUN = 5,      // l. 실행 대기
  STATE_RUNNING = 6        // m. 실행 중
};

// 공용 캘리브레이션 스크래치 버퍼 (362 Bytes - 스윕/FSR 측정 시 순차 재사용)
uint16_t g_calibScratch[MAX_LUT_SIZE];

// 전역 객체
Servo fingerServo[NUM_MOTORS];
LutCalibrator calibrator[NUM_MOTORS];
// [UNO 전환: Wi-Fi / NVS 전역 객체 비활성화]
// Preferences prefs;
// AsyncWebServer server(80);
// AsyncWebSocket ws("/ws");

// 런타임 설정 파라미터 (C++11 위치 초기화)
DeviceConfig config = {
    0.25f,                    // ema_alpha
    35.0f,                    // max_step_alpha
    2.5f,                     // exp_curve_k
    0.25f,                    // coupling_gamma
    DEFAULT_STALL_CUTOFF,     // stall_cutoff_demand
    DEFAULT_STALL_SAFE_HOLD,  // stall_safe_demand
    DEFAULT_STALL_PROTECT_MS, // stall_protect_ms
#if NUM_MOTORS >= 2
    {DEFAULT_PRESSURE_MAX, DEFAULT_PRESSURE_MAX},
    {0, 0},
    {0, 0}
#else
    {DEFAULT_PRESSURE_MAX},
    {0},
    {0}
#endif
};

// 채널별 센서 및 제어 변수
uint16_t currentPressure[NUM_MOTORS] = {0};
float filteredPressure[NUM_MOTORS] = {0.0f};
uint16_t fsrZeroOffset[NUM_MOTORS] = {0};
uint16_t rawFsrAdc[NUM_MOTORS] = {0};
uint16_t rawFlexAdc[NUM_MOTORS] = {0};
bool flexSensorValid[NUM_MOTORS] = {false};

uint8_t desiredAngle[NUM_MOTORS] = {0};      // 목표 실제 손가락 각도
uint8_t desiredServoAngle[NUM_MOTORS] = {0}; // 1:1:1 LUT 목표 서보 각도
uint8_t currentAngle[NUM_MOTORS] = {0};      // 플렉스 센서 기반 현재 실제 손가락 각도
uint8_t servoTargetAngle[NUM_MOTORS] = {0};  // 현재 서보모터 지령 각도
int16_t angleDemand[NUM_MOTORS] = {0};       // 서보 각도 오차
int16_t appliedAlpha[NUM_MOTORS] = {0};      // 이번 주기 적용 변화량
int16_t rawPureAlpha[NUM_MOTORS] = {0};      // 전향 보상 전 순수 지수함수 변화량
bool isFlexingDir[NUM_MOTORS] = {true};      // 와이어 유격 보상 방향
uint16_t prevDirPressure[NUM_MOTORS] = {0};

// 시스템 상태 및 비동기 웹 명령 플래그
SystemState systemState = STATE_WAIT_ZERO;
bool isPaused = false;
bool isCalibratingNow = false;
bool isWaitingBootConfirm = true;
char calibStatusMsg[96] = "";
int8_t activeSweepMotorIdx = -1;

bool webBootConfirmRequested = false;
bool calibAbortRequested = false;
bool pauseToggleRequested = false;
bool restartCalibRequested = false;
bool useSavedNvsRequested = false;
int8_t gotoStageRequested = -1;
bool saveNvsRequested = false;
bool webSimEnabled = false;
uint16_t webSimPressure[NUM_MOTORS] = {0};
bool webSimBlock[NUM_MOTORS] = {false};

// USB 시리얼 통신 상태 (소형 버퍼, 힙 할당 없음)
bool usbSerialClientActive = false;
unsigned long lastUsbClientSeenMs = 0;
char serialRxBuf[128] = "";
uint8_t serialRxLen = 0;
bool serialRxOverflow = false;
bool serialRxLineReady = false;
bool configSyncRequested = false;
bool inSerialJsonTx = false;
bool inControlStep = false;
uint8_t deferredStallLogMask = 0;

// [UNO 전환: WebSocket 비동기 링 버퍼 비활성화]
// volatile uint32_t wsConnectedClientId = 0;
// volatile bool wsConnectLogPending = false;
// static portMUX_TYPE wsCmdMux = portMUX_INITIALIZER_UNLOCKED;
// #define WS_CMD_RING_SIZE 4
// static char pendingWsCmdRing[WS_CMD_RING_SIZE][256];
// volatile uint8_t wsCmdHead = 0;
// volatile uint8_t wsCmdTail = 0;

// 물리 버튼(D2) 디바운싱
bool lastBtnState = HIGH;
unsigned long lastBtnPressTime = 0;

// 안전 타이머
unsigned long highDemandStartTime[NUM_MOTORS] = {0};
bool isStallProtected[NUM_MOTORS] = {false};
unsigned long lastControlTime = 0;

// 전방 선언
void broadcastConfig(bool forceSend = false);
void broadcastTelemetry();
void saveSettings();
void pollUsbSerialCommands();
void serviceTransports();
void updateStateStatusMessage();
void runControlTickIfDue(bool quietLogs);

// ---------- 경량 시리얼 스트리밍 및 문자열 빌더 (vfprintf/snprintf_P/dtostrf 대체) ----------

void captureSerialRxBytes() {
  while (!serialRxLineReady && Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialRxOverflow) {
        serialRxOverflow = false;
        serialRxLen = 0;
      } else if (serialRxLen > 0) {
        serialRxBuf[serialRxLen] = '\0';
        serialRxLineReady = true;
      }
    } else if (!serialRxOverflow) {
      if (serialRxLen < sizeof(serialRxBuf) - 1) {
        serialRxBuf[serialRxLen++] = c;
      } else {
        serialRxOverflow = true;
        serialRxLen = 0;
      }
    }
  }
}

__attribute__((noinline)) void txRaw(const char *buf, size_t len, bool allowTick) {
  size_t pos = 0;
  while (pos < len) {
    if (allowTick) {
      pollUsbSerialCommands();
    } else {
      captureSerialRxBytes();
    }
    int avail = Serial.availableForWrite();
    if (avail > 0) {
      size_t chunk = (size_t)avail;
      if (chunk > len - pos) chunk = len - pos;
      Serial.write((const uint8_t *)(buf + pos), chunk);
      pos += chunk;
    } else if (allowTick && !inControlStep && systemState == STATE_RUNNING) {
      runControlTickIfDue(true);
    }
  }
}

__attribute__((noinline)) void txChr(char c, bool allowTick = true) {
  txRaw(&c, 1, allowTick);
}

__attribute__((noinline)) void txStr(const char *s, bool allowTick = true) {
  txRaw(s, strlen(s), allowTick);
}

__attribute__((noinline)) void txStrP(const char *pstr, bool allowTick = true) {
  char buf[32];
  size_t len = strlen_P(pstr);
  size_t pos = 0;
  while (pos < len) {
    size_t chunk = len - pos;
    if (chunk > sizeof(buf)) chunk = sizeof(buf);
    memcpy_P(buf, pstr + pos, chunk);
    txRaw(buf, chunk, allowTick);
    pos += chunk;
  }
}

__attribute__((noinline)) void txJsonEsc(const char *s, bool allowTick = true) {
  while (*s) {
    char c = *s++;
    if (c == '"' || c == '\\') {
      txChr('\\', allowTick);
      txChr(c, allowTick);
    } else if (c == '\n') {
      txStrP(PSTR("\\n"), allowTick);
    } else if (c == '\r') {
      txStrP(PSTR("\\r"), allowTick);
    } else {
      txChr(c, allowTick);
    }
  }
}

__attribute__((noinline)) void txUInt(uint32_t v, bool allowTick = true) {
  char buf[11];
  uint8_t idx = 0;
  do {
    buf[idx++] = (char)('0' + (v % 10UL));
    v /= 10UL;
  } while (v > 0);
  while (idx > 0) {
    txChr(buf[--idx], allowTick);
  }
}

__attribute__((noinline)) void txInt(int32_t v, bool allowTick = true) {
  if (v < 0) {
    txChr('-', allowTick);
    txUInt((uint32_t)(-v), allowTick);
  } else {
    txUInt((uint32_t)v, allowTick);
  }
}

__attribute__((noinline)) void txFixed(float v, uint8_t dec, bool allowTick = true) {
  if (v < 0.0f) {
    txChr('-', allowTick);
    v = -v;
  }
  uint32_t mult = (dec == 1) ? 10UL : 100UL;
  uint32_t scaled = (uint32_t)(v * (float)mult + 0.5f);
  txUInt(scaled / mult, allowTick);
  txChr('.', allowTick);
  uint32_t frac = scaled % mult;
  if (dec == 2 && frac < 10UL) {
    txChr('0', allowTick);
  }
  txUInt(frac, allowTick);
}

__attribute__((noinline)) void jsonKeyP(const char *kP) {
  txChr(',');
  txChr('"');
  txStrP(kP);
  txStrP(PSTR("\":"));
}

__attribute__((noinline)) void jsonUInt(const char *kP, uint32_t v) {
  jsonKeyP(kP);
  txUInt(v);
}

__attribute__((noinline)) void jsonInt(const char *kP, int32_t v) {
  jsonKeyP(kP);
  txInt(v);
}

__attribute__((noinline)) void jsonBool(const char *kP, bool b) {
  jsonKeyP(kP);
  txStrP(b ? PSTR("true") : PSTR("false"));
}

__attribute__((noinline)) void jsonFixed(const char *kP, float v, uint8_t dec) {
  jsonKeyP(kP);
  txFixed(v, dec);
}

// calibStatusMsg 빌더 (snprintf_P 대체)
static uint8_t msgLen = 0;

void msgClear() {
  msgLen = 0;
  calibStatusMsg[0] = '\0';
}

void msgChr(char c) {
  if ((size_t)msgLen + 1U < sizeof(calibStatusMsg)) {
    calibStatusMsg[msgLen++] = c;
    calibStatusMsg[msgLen] = '\0';
  }
}

void msgStrP(const char *pstr) {
  char c;
  while ((c = (char)pgm_read_byte(pstr++)) != '\0') {
    if ((size_t)msgLen + 1U >= sizeof(calibStatusMsg)) break;
    calibStatusMsg[msgLen++] = c;
  }
  calibStatusMsg[msgLen] = '\0';
}

void msgUInt(uint16_t v) {
  char buf[6];
  uint8_t idx = 0;
  do {
    buf[idx++] = (char)('0' + (v % 10U));
    v /= 10U;
  } while (v > 0);
  while (idx > 0) {
    msgChr(buf[--idx]);
  }
}

void msgDeciSigned(int16_t d) {
  if (d < 0) {
    msgChr('-');
    d = (int16_t)(-d);
  } else {
    msgChr('+');
  }
  msgUInt((uint16_t)(d / 10));
  msgChr('.');
  msgUInt((uint16_t)(d % 10));
}

// 경량 로그 프레임 송신기 (vfprintf 제거)
bool logBegin(const char *lvlP) {
  if (inSerialJsonTx) return false;
  inSerialJsonTx = true;
  if (usbSerialClientActive) {
    txStrP(PSTR("@JSON:{\"type\":\"log\",\"level\":\""));
    txStrP(lvlP);
    txStrP(PSTR("\",\"msg\":\""));
  }
  return true;
}

void logEnd() {
  if (usbSerialClientActive) {
    txStrP(PSTR("\"}\n"));
  } else {
    txStrP(PSTR("\r\n"), false);
  }
  inSerialJsonTx = false;
}

__attribute__((noinline)) void logMsgP(const char *lvlP, const char *msgP) {
  if (!logBegin(lvlP)) return;
  if (usbSerialClientActive) {
    // PROGMEM 메시지는 JSON 안전 문자만 포함
    txStrP(msgP);
  } else {
    txStrP(msgP, false);
  }
  logEnd();
}

__attribute__((noinline)) void logChTagP(const char *lvlP, const char *prefixP, int ch, const char *suffixP) {
  if (!logBegin(lvlP)) return;
  bool tick = usbSerialClientActive;
  txStrP(prefixP, tick);
  txUInt((uint32_t)(ch + 1), tick);
  txStrP(suffixP, tick);
  logEnd();
}

/**
 * @brief 모든 활성 모터가 1:1:1 LUT 캘리브레이션을 완료했는지 확인
 */
bool allMotorsReady() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (!calibrator[i].isFullyReady()) {
      return false;
    }
  }
  return true;
}

void resetWebSimState() {
  webSimEnabled = false;
  for (int i = 0; i < NUM_MOTORS; i++) {
    webSimPressure[i] = 0;
    webSimBlock[i] = false;
  }
}

/**
 * @brief 모든 서보를 0도로 안전하게 복귀 (기본값: 20°씩 점진적 복귀)
 */
__attribute__((noinline)) void setAllServosZero(bool gradual = true) {
  if (gradual) {
    bool anyMoved = false;
    while (true) {
      bool stepMoved = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        if (servoTargetAngle[i] > 0) {
          servoTargetAngle[i] = (servoTargetAngle[i] > SERVO_RETURN_STEP_DEG)
                                    ? (uint8_t)(servoTargetAngle[i] - SERVO_RETURN_STEP_DEG)
                                    : 0;
          if (fingerServo[i].attached()) {
            fingerServo[i].write(servoTargetAngle[i]);
          }
          stepMoved = true;
          anyMoved = true;
        }
      }
      if (!stepMoved) break;
      unsigned long waitStart = millis();
      while (millis() - waitStart < SERVO_RETURN_STEP_MS) {
        serviceTransports();
        delay(5);
      }
    }
    if (anyMoved) {
      unsigned long settleStart = millis();
      while (millis() - settleStart < SERVO_ZERO_SETTLE_MS) {
        serviceTransports();
        delay(5);
      }
    }
  }

  for (int i = 0; i < NUM_MOTORS; i++) {
    servoTargetAngle[i] = 0;
    desiredServoAngle[i] = 0;
    desiredAngle[i] = 0;
    angleDemand[i] = 0;
    appliedAlpha[i] = 0;
    rawPureAlpha[i] = 0;
    highDemandStartTime[i] = 0;
    isStallProtected[i] = false;
    isFlexingDir[i] = false;
    prevDirPressure[i] = 0;
    if (fingerServo[i].attached()) {
      fingerServo[i].write(0);
    }
  }
}

/**
 * @brief FSR 센서 매우 짧은 시간 내 다중 샘플링 후 기하평균(Geometric Mean) 반환
 */
__attribute__((noinline)) uint16_t readFsrAdcGeometric(int ch) {
  (void)analogRead(FSR_PINS[ch]);

  float sumLog = 0.0f;
  uint8_t nonZeroCount = 0;
  for (uint8_t i = 0; i < FSR_GEO_SAMPLES; i++) {
    int v = analogRead(FSR_PINS[ch]);
    if (v > 0) {
      nonZeroCount++;
      sumLog += logf((float)(v + 1));
    }
  }
  if (nonZeroCount == 0) {
    return 0;
  }
  float geo = expf(sumLog / (float)FSR_GEO_SAMPLES) - 1.0f;
  return (uint16_t)constrain((int)roundf(geo), 0, ADC_MAX_INT);
}

/**
 * @brief 20ms 제어 주기마다 FSR 기하평균 샘플링, 영점 보정 및 EMA 필터링 수행
 */
void updateLocalFsrPressure() {
  float currentAlpha = config.ema_alpha;
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    uint16_t rawVal = readFsrAdcGeometric(ch);
    rawFsrAdc[ch] = rawVal;
    int zeroAdjusted = (int)rawVal - (int)fsrZeroOffset[ch];
    if (zeroAdjusted < 0) zeroAdjusted = 0;

    filteredPressure[ch] = (currentAlpha * (float)zeroAdjusted) +
                           ((1.0f - currentAlpha) * filteredPressure[ch]);
    int rounded = (int)roundf(filteredPressure[ch]);
    if (rounded < FSR_RUNTIME_DEADZONE) rounded = 0;
    currentPressure[ch] = (uint16_t)constrain(rounded, 0, ADC_MAX_INT);
  }
}

/**
 * @brief 플렉스 센서 원시 ADC 및 현재 실제 각도 갱신 (0.1 ADC 절사 평균 16회)
 */
void updateFlexReadings() {
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    uint16_t deciAdc = calibrator[ch].readFlexDeciAdc(16);
    uint16_t adc = (uint16_t)((deciAdc + 5U) / 10U);
    rawFlexAdc[ch] = adc;
    flexSensorValid[ch] = calibrator[ch].isFlexSensorValid(adc);
    if (webSimEnabled && webSimBlock[ch]) {
      continue;
    }
    if (calibrator[ch].isCalibrated && flexSensorValid[ch]) {
      currentAngle[ch] = calibrator[ch].readCurrentFingerAngleFromDeci(deciAdc);
    } else {
      currentAngle[ch] = 0;
    }
  }
}

/**
 * @brief 현재 상태(systemState)에 맞는 안내 메시지 갱신
 */
__attribute__((noinline)) void updateStateStatusMessage() {
  isWaitingBootConfirm = (systemState != STATE_RUNNING && !isCalibratingNow);
  msgClear();
  switch (systemState) {
  case STATE_WAIT_ZERO:
    msgStrP(allMotorsReady()
                ? PSTR("[1/6] 영점 대기 (D2짧게:보정 / 길게:LUT로드)")
                : PSTR("[1/6] 영점 대기 (서보0°, D2/웹)"));
    break;
  case STATE_WAIT_M2_SWEEP:
    msgStrP(PSTR("[2/6] 2번 모터 탐색 대기"));
    break;
  case STATE_WAIT_M1_SWEEP:
    msgStrP(PSTR("[3/6] 1번 모터 탐색 대기"));
    break;
  case STATE_WAIT_FSR1:
    msgStrP(PSTR("[4/6] 1번 FSR 측정 대기"));
    break;
  case STATE_WAIT_FSR2:
    msgStrP(PSTR("[5/6] 2번 FSR 측정 대기"));
    break;
  case STATE_WAIT_RUN:
    msgStrP(PSTR("[6/6] 보정 완료! 진행 시 LUT 구동"));
    break;
  case STATE_RUNNING:
    break;
  }
}

/**
 * @brief 일시정지/잠금 상태 전환 (STATE_RUNNING 전용)
 */
__attribute__((noinline)) void togglePauseState() {
  isPaused = !isPaused;
  if (isPaused) {
    setAllServosZero(true);
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].detach();
    }
    digitalWrite(STATUS_LED_PIN, LOW);
    logMsgP(PSTR("warn"), PSTR("[LOCK] 일시정지/잠금 (20°씩 점진 0° 복귀 및 토크 해제)"));
  } else {
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
      fingerServo[i].write(0);
      servoTargetAngle[i] = 0;
    }
    digitalWrite(STATUS_LED_PIN, HIGH);
    logMsgP(PSTR("info"), PSTR("[UNLOCK] 일시정지 해제 -> 정상 구동 재개"));
  }
}

enum BootBtnEvent : uint8_t {
  BTN_EVT_NONE = 0,
  BTN_EVT_SHORT = 1,
  BTN_EVT_LONG = 2
};

/**
 * @brief 물리 버튼(D2) 눌림 감지 (디바운스 + 릴리즈 대기, 선택적 1.5초 롱프레스)
 */
__attribute__((noinline)) BootBtnEvent pollBootButtonEvent(bool allowLongPress) {
  bool reading = (digitalRead(BOOT_BTN_PIN) == HIGH);
  unsigned long now = millis();
  if (!reading && lastBtnState && (now - lastBtnPressTime > BTN_DEBOUNCE_MS)) {
    delay(30);
    if (digitalRead(BOOT_BTN_PIN) == LOW) {
      unsigned long pressStart = millis();
      bool isLong = false;
      while (digitalRead(BOOT_BTN_PIN) == LOW) {
        if (allowLongPress && !isLong && (millis() - pressStart >= BTN_LONG_PRESS_MS)) {
          isLong = true;
          for (uint8_t k = 0; k < 2; k++) {
            digitalWrite(STATUS_LED_PIN, LOW);
            delay(60);
            digitalWrite(STATUS_LED_PIN, HIGH);
            delay(60);
          }
        }
        serviceTransports();
        delay(10);
      }
      lastBtnPressTime = millis();
      lastBtnState = HIGH;
      return isLong ? BTN_EVT_LONG : BTN_EVT_SHORT;
    }
  }
  lastBtnState = reading;
  return BTN_EVT_NONE;
}

/**
 * @brief 물리 버튼(D2) 단발 눌림 감지 (디바운스 + 릴리즈 대기)
 */
bool consumeBootButtonPress() {
  return pollBootButtonEvent(false) != BTN_EVT_NONE;
}

/**
 * @brief 각도 오차에 따른 지수함수적 변화량 계산
 */
int16_t computeExponentialAlpha(int16_t demand) {
  if (demand == 0) return 0;

  int16_t sign = (demand > 0) ? 1 : -1;
  float absDemand = (float)abs(demand);
  if (absDemand > 180.0f) absDemand = 180.0f;

  float normalized = absDemand / 180.0f;
  float k = config.exp_curve_k;
  if (k < 0.05f) k = 0.05f;
  float expFactor = (expf(k * normalized) - 1.0f) / (expf(k) - 1.0f);

  float rawAlpha = config.max_step_alpha * expFactor;
  int16_t step = (int16_t)roundf(rawAlpha);
  if (step < 1) step = 1;

  return sign * step;
}

/**
 * @brief 캘리브레이션 중 통신/중단/텔레메트리 확인 콜백
 */
bool calibStepCallback() {
  serviceTransports();

  if (consumeBootButtonPress()) {
    calibAbortRequested = true;
    logMsgP(PSTR("warn"), PSTR("[CALIB] 버튼 입력 -> 현재 캘리브레이션 중단"));
  }
  if (pauseToggleRequested) {
    pauseToggleRequested = false;
    calibAbortRequested = true;
  }

  if (calibAbortRequested) {
    return true;
  }

  static unsigned long lastCalibTel = 0;
  unsigned long now = millis();
  if (now - lastCalibTel >= TELEMETRY_INTERVAL_MS) {
    lastCalibTel = now;
    for (int ch = 0; ch < NUM_MOTORS; ch++) {
      rawFsrAdc[ch] = readFsrAdcGeometric(ch);
      rawFlexAdc[ch] = calibrator[ch].readFlexAdc();
      flexSensorValid[ch] = calibrator[ch].isFlexSensorValid(rawFlexAdc[ch]);
    }
    broadcastTelemetry();
  }
  return false;
}

__attribute__((noinline)) bool waitOneSecondBeforeCalib(const char *stageLabelP) {
  msgClear();
  msgStrP(stageLabelP);
  msgStrP(PSTR(": 1초 뒤 시작..."));
  if (logBegin(PSTR("calib"))) {
    bool tick = usbSerialClientActive;
    txStrP(PSTR("[WAIT 1s] "), tick);
    txStrP(stageLabelP, tick);
    txStrP(PSTR(" - 1초 뒤 시작"), tick);
    logEnd();
  }
  broadcastTelemetry();
  return !LutCalibrator::waitWithAbortCheck(CALIB_BOOT_DELAY_MS, calibStepCallback);
}

uint16_t getMotorEepromAddr(int ch) {
  return (ch == MOTOR_OUTER_IDX) ? EEPROM_M1_ADDR : EEPROM_M2_ADDR;
}

__attribute__((noinline)) void writeConfigToEeprom() {
  ConfigEepromRecord rec;
  memset(&rec, 0, sizeof(rec));
  rec.magic = EEPROM_CFG_MAGIC;
  rec.version = EEPROM_CFG_VERSION;
  rec.stall_cutoff_demand = config.stall_cutoff_demand;
  rec.stall_safe_demand = config.stall_safe_demand;
  rec.stall_protect_ms = config.stall_protect_ms;
  rec.ema_alpha = config.ema_alpha;
  rec.max_step_alpha = config.max_step_alpha;
  rec.exp_curve_k = config.exp_curve_k;
  rec.coupling_gamma = config.coupling_gamma;
  rec.fsr_zero[0] = fsrZeroOffset[0];
#if NUM_MOTORS >= 2
  rec.fsr_zero[1] = fsrZeroOffset[1];
#else
  rec.fsr_zero[1] = 0;
#endif
  rec.crc16 = crc16Update(0xFFFFU, (const uint8_t *)&rec, sizeof(rec) - sizeof(rec.crc16));
  eeprom_update_block(&rec, (void *)(uintptr_t)EEPROM_CFG_ADDR, sizeof(rec));
}

/**
 * @brief (c) FSR 및 플렉스 센서 영점 저장 실행
 */
__attribute__((noinline)) bool runZeroCalibration() {
  isCalibratingNow = true;
  isWaitingBootConfirm = false;
  calibAbortRequested = false;
  setAllServosZero();

  if (!waitOneSecondBeforeCalib(PSTR("영점 저장"))) {
    msgClear();
    msgStrP(PSTR("[중단] 영점 저장 취소"));
    isCalibratingNow = false;
    return false;
  }

  msgClear();
  msgStrP(PSTR("FSR·플렉스 영점 측정중..."));
  logMsgP(PSTR("calib"), PSTR("[ZERO] 영점 측정 시작..."));
  broadcastTelemetry();

  float fsrLogSum[NUM_MOTORS] = {0.0f};
  uint32_t flexSum[NUM_MOTORS] = {0};

  for (int i = 0; i < ZERO_SAMPLE_COUNT; i++) {
    for (int ch = 0; ch < NUM_MOTORS; ch++) {
      uint16_t fsrVal = readFsrAdcGeometric(ch);
      if (fsrVal > 0) {
        fsrLogSum[ch] += logf((float)(fsrVal + 1));
      }
      flexSum[ch] += (uint32_t)calibrator[ch].readFlexAdc();
    }
    if (LutCalibrator::waitWithAbortCheck(10, calibStepCallback)) {
      msgClear();
      msgStrP(PSTR("[중단] 영점 저장 취소"));
      isCalibratingNow = false;
      return false;
    }
  }

  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    fsrZeroOffset[ch] = (uint16_t)constrain(
        (int)roundf(expf(fsrLogSum[ch] / (float)ZERO_SAMPLE_COUNT) - 1.0f), 0, ADC_MAX_INT);
    uint16_t flexZero = (uint16_t)(flexSum[ch] / ZERO_SAMPLE_COUNT);
    rawFsrAdc[ch] = fsrZeroOffset[ch];
    rawFlexAdc[ch] = flexZero;
    filteredPressure[ch] = 0.0f;
    currentPressure[ch] = 0;
    calibrator[ch].setFlexZero(flexZero);
    flexSensorValid[ch] = calibrator[ch].isFlexSensorValid(flexZero);

    calibrator[ch].saveToEeprom(getMotorEepromAddr(ch), fsrZeroOffset[ch]);

    if (logBegin(PSTR("calib"))) {
      bool tick = usbSerialClientActive;
      uint16_t mv = LutCalibrator::adcToMillivolts(flexZero);
      txStrP(PSTR("[ZERO #"), tick);
      txUInt((uint32_t)(ch + 1), tick);
      txStrP(PSTR("] FSR="), tick);
      txUInt(fsrZeroOffset[ch], tick);
      txStrP(PSTR(", Flex="), tick);
      txUInt(flexZero, tick);
      txStrP(PSTR(" ("), tick);
      txUInt(mv / 1000U, tick);
      txChr('.', tick);
      uint16_t cV = (mv % 1000U) / 10U;
      if (cV < 10U) txChr('0', tick);
      txUInt(cV, tick);
      txStrP(flexSensorValid[ch] ? PSTR("V, OK)") : PSTR("V, RANGE!)"), tick);
      logEnd();
    }
  }
  writeConfigToEeprom();

  isCalibratingNow = false;
  return true;
}

/**
 * @brief 모터 스윕 진행률 콜백
 */
void onMotorSweepProgress(uint8_t angle, bool isUp, uint8_t maxAng, int16_t deltaDeciAdc) {
  if (activeSweepMotorIdx >= 0 && activeSweepMotorIdx < NUM_MOTORS) {
    servoTargetAngle[activeSweepMotorIdx] = angle;
    msgClear();
    msgUInt((uint16_t)(activeSweepMotorIdx + 1));
    msgStrP(isUp ? PSTR("번 상승: ") : PSTR("번 하강: "));
    msgUInt(angle);
    msgChr('/');
    msgUInt(maxAng);
    msgStrP(PSTR("° (Δ"));
    msgDeciSigned(deltaDeciAdc);
    msgStrP(PSTR(" ADC)"));
  }
}

/**
 * @brief (e, g) 단일 모터 0° -> 180°(한계각) -> 0° 양방향 스윕 및 EEPROM 저장
 */
__attribute__((noinline)) bool runMotorSweep(int ch) {
  isCalibratingNow = true;
  isWaitingBootConfirm = false;
  calibAbortRequested = false;
  activeSweepMotorIdx = (int8_t)ch;
  setAllServosZero();

  const char *stageLabelP = (ch == 0) ? PSTR("1번 모터 탐색") : PSTR("2번 모터 탐색");
  if (!waitOneSecondBeforeCalib(stageLabelP)) {
    activeSweepMotorIdx = -1;
    isCalibratingNow = false;
    msgClear();
    msgStrP(PSTR("[중단됨] 모터 탐색 중단"));
    return false;
  }

  logChTagP(PSTR("calib"), PSTR("[SWEEP #"), ch, PSTR("] 0°->180°->0° 스윕 시작 (0.5초/1°)..."));
  const char *errP = nullptr;
  bool ok = calibrator[ch].runBidirectionalFlexSweep(
      fingerServo[ch], calibStepCallback, onMotorSweepProgress, &errP);

  activeSweepMotorIdx = -1;
  servoTargetAngle[ch] = 0;
  fingerServo[ch].write(0);
  isCalibratingNow = false;

  if (!ok) {
    if (!errP) errP = PSTR("오류");
    if (logBegin(PSTR("warn"))) {
      bool tick = usbSerialClientActive;
      txStrP(PSTR("[SWEEP #"), tick);
      txUInt((uint32_t)(ch + 1), tick);
      txStrP(PSTR("] 실패: "), tick);
      txStrP(errP, tick);
      logEnd();
    }
    msgClear();
    msgStrP(PSTR("[재측정] "));
    msgUInt((uint16_t)(ch + 1));
    msgStrP(PSTR("번: "));
    msgStrP(errP);
    return false;
  }

  config.extend_limit_angle[ch] = calibrator[ch].p.extendLimitAngle;
  config.flex_limit_angle[ch] = calibrator[ch].p.flexLimitAngle;
  calibrator[ch].saveToEeprom(getMotorEepromAddr(ch), fsrZeroOffset[ch]);

  if (logBegin(PSTR("calib"))) {
    bool tick = usbSerialClientActive;
    uint16_t dExt = calibrator[ch].p.flexDeciExtend;
    uint16_t dFlx = calibrator[ch].p.flexDeciFlex;
    int dSpan = abs((int)dFlx - (int)dExt);
    txStrP(PSTR("[SWEEP #"), tick);
    txUInt((uint32_t)(ch + 1), tick);
    txStrP(PSTR("] 완료(EEPROM)! 최대="), tick);
    txUInt(calibrator[ch].p.flexLimitAngle, tick);
    txStrP(PSTR("° (0°="), tick);
    txUInt(dExt / 10U, tick);
    txChr('.', tick);
    txUInt(dExt % 10U, tick);
    txStrP(PSTR(", Δ"), tick);
    txUInt((uint32_t)(dSpan / 10), tick);
    txChr('.', tick);
    txUInt((uint32_t)(dSpan % 10), tick);
    txStrP(PSTR(" ADC)"), tick);
    logEnd();
  }
  return true;
}

static uint16_t readFsrZeroAdjusted(int ch) {
  uint16_t rawVal = readFsrAdcGeometric(ch);
  rawFsrAdc[ch] = rawVal;
  int zeroAdj = (int)rawVal - (int)fsrZeroOffset[ch];
  if (zeroAdj < 0) zeroAdj = 0;
  currentPressure[ch] = (uint16_t)zeroAdj;
  return (uint16_t)zeroAdj;
}

static bool fsrWaitStep(int ch) {
  if (LutCalibrator::waitWithAbortCheck(FSR_CALIB_BASE_MS, calibStepCallback)) {
    isCalibratingNow = false;
    msgClear();
    msgStrP(PSTR("[중단] FSR 측정 취소"));
    return true;
  }
  return false;
}

/**
 * @brief (i, k) 단일 채널 FSR 캘리브레이션 (t=0 ~ t=t_0 측정 -> 1:1:1 LUT 생성 -> EEPROM 저장)
 */
__attribute__((noinline)) bool runFsrCalibration(int ch) {
  if (!calibrator[ch].isCalibrated) {
    logChTagP(PSTR("warn"), PSTR("[FSR #"), ch, PSTR("] 모터 탐색 먼저 필요"));
    return false;
  }

  isCalibratingNow = true;
  isWaitingBootConfirm = false;
  calibAbortRequested = false;
  setAllServosZero();

  const char *stageLabelP = (ch == 0) ? PSTR("1번 FSR") : PSTR("2번 FSR");
  if (!waitOneSecondBeforeCalib(stageLabelP)) {
    isCalibratingNow = false;
    msgClear();
    msgStrP(PSTR("[중단] FSR 측정 취소"));
    return false;
  }

  // 0단계: 이미 눌려있다면 완전히 뗄 때까지 대기
  int releaseConfirm = 0;
  bool wasPrePressed = false;
  while (true) {
    uint16_t zeroAdj = readFsrZeroAdjusted(ch);
    if (zeroAdj < FSR_START_THRESH) {
      releaseConfirm++;
      if (!wasPrePressed || releaseConfirm >= 5) {
        break;
      }
    } else {
      if (!wasPrePressed) {
        wasPrePressed = true;
        msgClear();
        msgUInt((uint16_t)(ch + 1));
        msgStrP(PSTR("번 FSR: 센서에서 힘을 빼세요"));
        logChTagP(PSTR("warn"), PSTR("[FSR #"), ch, PSTR("] 압력 감지됨. 떼주세요!"));
        broadcastTelemetry();
      }
      releaseConfirm = 0;
    }
    if (fsrWaitStep(ch)) return false;
  }

  // 1단계: FSR 값이 증가하기 시작하는 순간(t=0) 대기
  msgClear();
  msgUInt((uint16_t)(ch + 1));
  msgStrP(PSTR("번 FSR: 최대까지 일정하게 밟으세요"));
  logChTagP(PSTR("calib"), PSTR("[FSR #"), ch, PSTR("] 대기중... 0->최대 가압"));
  broadcastTelemetry();

  int riseConfirm = 0;
  uint16_t firstSample = 0;
  while (true) {
    uint16_t zeroAdj = readFsrZeroAdjusted(ch);
    if (zeroAdj >= FSR_START_THRESH) {
      riseConfirm++;
      firstSample = zeroAdj;
      if (riseConfirm >= 2) break;
    } else {
      riseConfirm = 0;
    }
    if (fsrWaitStep(ch)) return false;
  }

  // 2단계: t=0 ~ t_0 공용 스크래치 버퍼 기록 (버퍼 포화 시 자동 2배 간벌)
  uint16_t sampleStepMs = FSR_CALIB_BASE_MS;
  uint16_t elapsedSinceSample = 0;
  int count = 0;
  g_calibScratch[count++] = 0;
  g_calibScratch[count++] = firstSample;

  uint16_t peakVal = firstSample;
  int peakIdx = 1;
  unsigned long startMs = millis() - FSR_CALIB_BASE_MS;
  unsigned long peakElapsedMs = FSR_CALIB_BASE_MS;
  int releaseCount = 0;

  msgClear();
  msgUInt((uint16_t)(ch + 1));
  msgStrP(PSTR("번 FSR 기록중(t=0)... 최대 후 떼세요"));
  logChTagP(PSTR("calib"), PSTR("[FSR #"), ch, PSTR("] t=0 시작!"));
  broadcastTelemetry();

  while (true) {
    if (fsrWaitStep(ch)) return false;

    uint16_t curVal = readFsrZeroAdjusted(ch);

    unsigned long elapsed = millis() - startMs;
    elapsedSinceSample += FSR_CALIB_BASE_MS;

    if (elapsedSinceSample >= sampleStepMs) {
      elapsedSinceSample = 0;
      if (count >= MAX_LUT_SIZE) {
        if (sampleStepMs >= 320U) break;
        int newCount = (MAX_LUT_SIZE + 1) / 2;
        for (int i = 0; i < newCount; i++) {
          g_calibScratch[i] = g_calibScratch[i * 2];
        }
        count = newCount;
        sampleStepMs *= 2U;
        peakVal = 0;
        peakIdx = 0;
        for (int i = 0; i < count; i++) {
          if (g_calibScratch[i] > peakVal) {
            peakVal = g_calibScratch[i];
            peakIdx = i;
          }
        }
      }
      g_calibScratch[count] = curVal;
      if (curVal > peakVal) {
        peakVal = curVal;
        peakIdx = count;
        peakElapsedMs = elapsed;
        releaseCount = 0;
      }
      count++;
    } else if (curVal > peakVal) {
      peakVal = curVal;
      if (count > 0) {
        g_calibScratch[count - 1] = curVal;
        peakIdx = count - 1;
      }
      peakElapsedMs = elapsed;
      releaseCount = 0;
    }

    if (curVal <= peakVal && peakVal >= MIN_VALID_PRESSURE_MAX) {
      if ((uint32_t)curVal * 100UL < (uint32_t)peakVal * 65UL) {
        releaseCount++;
        if (releaseCount >= 13) break;
      } else {
        releaseCount = 0;
      }
      if (elapsed - peakElapsedMs >= 2000UL) break;
    }
  }

  // 3단계: 0 ~ peakIdx 구간으로 1:1:1 LUT 추출
  const char *errP = nullptr;
  bool ok = calibrator[ch].buildFsrLutFromUniformSeries(
      g_calibScratch, peakIdx + 1, sampleStepMs, &errP);

  currentPressure[ch] = 0;
  filteredPressure[ch] = 0.0f;
  isCalibratingNow = false;

  if (!ok) {
    if (!errP) errP = PSTR("재측정 필요");
    if (logBegin(PSTR("warn"))) {
      bool tick = usbSerialClientActive;
      txStrP(PSTR("[CALIB FSR #"), tick);
      txUInt((uint32_t)(ch + 1), tick);
      txStrP(PSTR("] "), tick);
      txStrP(errP, tick);
      logEnd();
    }
    msgClear();
    msgStrP(PSTR("[재측정] "));
    msgUInt((uint16_t)(ch + 1));
    msgStrP(PSTR("번 FSR: "));
    msgStrP(errP);
    return false;
  }

  config.fsr_max_pressure[ch] = calibrator[ch].p.pressureMax;
  calibrator[ch].saveToEeprom(getMotorEepromAddr(ch), fsrZeroOffset[ch]);

  if (logBegin(PSTR("calib"))) {
    bool tick = usbSerialClientActive;
    uint8_t mid = calibrator[ch].p.flexLimitAngle / 2;
    uint32_t t0Ms = (uint32_t)peakIdx * (uint32_t)sampleStepMs;
    txStrP(PSTR("[CALIB FSR #"), tick);
    txUInt((uint32_t)(ch + 1), tick);
    txStrP(PSTR("] LUT 저장! t0="), tick);
    txUInt(t0Ms, tick);
    txStrP(PSTR("ms, max="), tick);
    txUInt(calibrator[ch].p.pressureMax, tick);
    txStrP(PSTR(" | 50%: S"), tick);
    txUInt(mid, tick);
    txStrP(PSTR("°/F"), tick);
    txUInt(calibrator[ch].getTargetFingerAngle(mid, true), tick);
    txStrP(PSTR("°/U"), tick);
    txUInt(calibrator[ch].getFsrValueAtServoAngle(mid, true), tick);
    txStrP(PSTR("·D"), tick);
    txUInt(calibrator[ch].getFsrValueAtServoAngle(mid, false), tick);
    logEnd();
  }
  return true;
}

/**
 * @brief EEPROM 설정 및 1:1:1 LUT 로드
 */
__attribute__((noinline)) bool loadSettings() {
  ConfigEepromRecord rec;
  eeprom_read_block(&rec, (const void *)(uintptr_t)EEPROM_CFG_ADDR, sizeof(rec));
  uint16_t calcCrc = crc16Update(0xFFFFU, (const uint8_t *)&rec, sizeof(rec) - sizeof(rec.crc16));
  if (rec.magic == EEPROM_CFG_MAGIC && rec.version == EEPROM_CFG_VERSION && rec.crc16 == calcCrc) {
    config.ema_alpha = clampF32(rec.ema_alpha, 0.05f, 0.95f);
    config.max_step_alpha = clampF32(rec.max_step_alpha, 1.0f, 90.0f);
    config.exp_curve_k = clampF32(rec.exp_curve_k, 0.1f, 8.0f);
    config.coupling_gamma = clampF32(rec.coupling_gamma, 0.0f, 1.0f);
    config.stall_safe_demand = (uint8_t)clampI32(rec.stall_safe_demand, 30, 175);
    config.stall_cutoff_demand = (uint8_t)clampI32(rec.stall_cutoff_demand, config.stall_safe_demand, 180);
    config.stall_protect_ms = (uint32_t)clampI32((int32_t)rec.stall_protect_ms, 500L, 30000L);
    fsrZeroOffset[0] = min((uint16_t)ADC_MAX_INT, rec.fsr_zero[0]);
#if NUM_MOTORS >= 2
    fsrZeroOffset[1] = min((uint16_t)ADC_MAX_INT, rec.fsr_zero[1]);
#endif
  }

  bool allLoaded = true;
  for (int i = 0; i < NUM_MOTORS; i++) {
    uint16_t motorZero = fsrZeroOffset[i];
    bool ok = calibrator[i].loadFromEeprom(getMotorEepromAddr(i), motorZero);
    fsrZeroOffset[i] = min((uint16_t)ADC_MAX_INT, motorZero);
    config.extend_limit_angle[i] = calibrator[i].p.extendLimitAngle;
    config.flex_limit_angle[i] = calibrator[i].p.flexLimitAngle;
    config.fsr_max_pressure[i] = calibrator[i].p.pressureMax;
    if (!ok) {
      allLoaded = false;
    }
  }
  return allLoaded;
}

/**
 * @brief 파라미터 및 모든 채널 1:1:1 LUT EEPROM 영구 저장
 */
__attribute__((noinline)) void saveSettings() {
  writeConfigToEeprom();
  for (int i = 0; i < NUM_MOTORS; i++) {
    calibrator[i].saveToEeprom(getMotorEepromAddr(i), fsrZeroOffset[i]);
  }
  logMsgP(PSTR("info"), PSTR("[EEPROM] 파라미터 및 1:1:1 LUT 영구 저장 완료"));
}

__attribute__((noinline)) void jsonKeyChP(const char *kP, int ch, bool numSuffix) {
  txChr(',');
  txChr('"');
  txStrP(kP);
  if (ch == 1 || numSuffix) {
    txChr((char)('1' + ch));
  }
  txStrP(PSTR("\":"));
}

__attribute__((noinline)) void jsonUIntCh(const char *kP, int ch, bool numSuffix, uint32_t v) {
  jsonKeyChP(kP, ch, numSuffix);
  txUInt(v);
}

__attribute__((noinline)) void jsonIntCh(const char *kP, int ch, bool numSuffix, int32_t v) {
  jsonKeyChP(kP, ch, numSuffix);
  txInt(v);
}

__attribute__((noinline)) void jsonBoolCh(const char *kP, int ch, bool numSuffix, bool b) {
  jsonKeyChP(kP, ch, numSuffix);
  txStrP(b ? PSTR("true") : PSTR("false"));
}

/**
 * @brief 웹 클라이언트에 현재 설정 파라미터 전송
 */
__attribute__((noinline)) void broadcastConfig(bool forceSend) {
  if (!forceSend && !usbSerialClientActive) return;
  if (inSerialJsonTx) return;

  inSerialJsonTx = true;
  txStrP(PSTR("@JSON:{\"type\":\"config\""));
  jsonUInt(PSTR("motors"), NUM_MOTORS);
  jsonUInt(PSTR("state"), (uint32_t)systemState);
  jsonBool(PSTR("nvs_ready"), allMotorsReady());
  jsonBool(PSTR("sim"), webSimEnabled);
  jsonFixed(PSTR("ema_alpha"), config.ema_alpha, 2);
  jsonFixed(PSTR("max_step"), config.max_step_alpha, 1);
  jsonFixed(PSTR("exp_k"), config.exp_curve_k, 2);
  jsonFixed(PSTR("gamma"), config.coupling_gamma, 2);
  jsonUInt(PSTR("stall_cut"), config.stall_cutoff_demand);
  jsonUInt(PSTR("stall_safe"), config.stall_safe_demand);
  jsonUInt(PSTR("stall_ms"), config.stall_protect_ms);

  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    LutCalibrator &m = calibrator[ch];
    jsonUIntCh(PSTR("ext"), ch, true, m.p.extendLimitAngle);
    jsonUIntCh(PSTR("flx"), ch, true, m.p.flexLimitAngle);
    jsonBoolCh(PSTR("cal"), ch, true, m.isCalibrated);
    jsonBoolCh(PSTR("pcal"), ch, true, m.isPressureCalibrated);
    jsonUIntCh(PSTR("pmax"), ch, true, m.p.pressureMax);
    jsonUIntCh(PSTR("zero"), ch, true, fsrZeroOffset[ch]);
    jsonUIntCh(PSTR("fext"), ch, true, m.p.flexAdcExtend);
    jsonUIntCh(PSTR("fflx"), ch, true, m.p.flexAdcFlex);
  }

  txStrP(PSTR("}\n"));
  inSerialJsonTx = false;
}

/**
 * @brief 실시간 텔레메트리 USB 웹 시리얼 브로드캐스트
 */
__attribute__((noinline)) void broadcastTelemetry() {
  if (!usbSerialClientActive || inSerialJsonTx) return;

  inSerialJsonTx = true;
  bool useSimVal = webSimEnabled && (systemState == STATE_RUNNING);

  txStrP(PSTR("@JSON:{\"type\":\"telemetry\""));
  jsonUInt(PSTR("motors"), NUM_MOTORS);
  jsonUInt(PSTR("state"), (uint32_t)systemState);
  jsonBool(PSTR("nvs_ready"), allMotorsReady());
  jsonBool(PSTR("sim"), webSimEnabled);

  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    LutCalibrator &m = calibrator[ch];
    jsonUIntCh(PSTR("p"), ch, false, useSimVal ? webSimPressure[ch] : currentPressure[ch]);
    jsonUIntCh(PSTR("fsr_raw"), ch, false, rawFsrAdc[ch]);
    jsonUIntCh(PSTR("flex_adc"), ch, false, rawFlexAdc[ch]);
    jsonBoolCh(PSTR("flex_ok"), ch, false, flexSensorValid[ch]);
    jsonUIntCh(PSTR("fext"), ch, false, m.p.flexAdcExtend);
    jsonUIntCh(PSTR("fflx"), ch, false, m.p.flexAdcFlex);
    jsonUIntCh(PSTR("pmax"), ch, true, m.p.pressureMax);
    jsonBoolCh(PSTR("pcal"), ch, true, m.isPressureCalibrated);
    jsonUIntCh(PSTR("zero"), ch, true, fsrZeroOffset[ch]);
    jsonUIntCh(PSTR("des"), ch, false, desiredAngle[ch]);
    jsonUIntCh(PSTR("d_srv"), ch, false, desiredServoAngle[ch]);
    jsonUIntCh(PSTR("a"), ch, false, currentAngle[ch]);
    jsonIntCh(PSTR("dem"), ch, false, angleDemand[ch]);
    jsonIntCh(PSTR("step"), ch, false, appliedAlpha[ch]);
    if (ch == 1) {
      jsonInt(PSTR("pure2"), rawPureAlpha[ch]);
    }
    jsonUIntCh(PSTR("target"), ch, false, servoTargetAngle[ch]);
    jsonUIntCh(PSTR("ext"), ch, false, m.p.extendLimitAngle);
    jsonUIntCh(PSTR("flx"), ch, false, m.p.flexLimitAngle);
    jsonBoolCh(PSTR("cal"), ch, false, m.isCalibrated);
    jsonBoolCh(PSTR("stall"), ch, false, isStallProtected[ch]);
    jsonIntCh(PSTR("dir"), ch, true, isFlexingDir[ch] ? 1 : -1);
  }

  jsonBool(PSTR("paused"), isPaused);
  jsonBool(PSTR("calibrating"), isCalibratingNow);
  jsonBool(PSTR("calib_wait"), isWaitingBootConfirm);
  jsonKeyP(PSTR("calib_msg"));
  txChr('"');
  txJsonEsc(calibStatusMsg);
  txStrP(PSTR("\"}\n"));
  inSerialJsonTx = false;
}

// ---------- 초경량 Zero-RAM 플랫 JSON/숫자 파서 (strtod/strtol 제거) ----------

bool parseLongSimple(const char *s, long &out) {
  while (*s == ' ' || *s == '\t') s++;
  bool neg = false;
  if (*s == '-') {
    neg = true;
    s++;
  } else if (*s == '+') {
    s++;
  }
  if (*s < '0' || *s > '9') return false;
  long val = 0;
  while (*s >= '0' && *s <= '9') {
    val = val * 10L + (*s - '0');
    s++;
  }
  out = neg ? -val : val;
  return true;
}

bool parseFloatSimple(const char *s, float &out) {
  while (*s == ' ' || *s == '\t') s++;
  bool neg = false;
  if (*s == '-') {
    neg = true;
    s++;
  } else if (*s == '+') {
    s++;
  }
  bool hasDigit = false;
  uint32_t intPart = 0;
  while (*s >= '0' && *s <= '9') {
    hasDigit = true;
    intPart = intPart * 10UL + (uint32_t)(*s - '0');
    s++;
  }
  uint16_t fracPart = 0;
  uint16_t fracDiv = 1;
  if (*s == '.') {
    s++;
    while (*s >= '0' && *s <= '9') {
      hasDigit = true;
      if (fracDiv < 1000U) {
        fracPart = fracPart * 10U + (uint16_t)(*s - '0');
        fracDiv *= 10U;
      }
      s++;
    }
  }
  if (!hasDigit) return false;
  float val = (float)intPart + ((float)fracPart / (float)fracDiv);
  out = neg ? -val : val;
  return true;
}

__attribute__((noinline)) const char *findJsonValuePtr(const char *json, const char *keyP) {
  size_t keyLen = strlen_P(keyP);
  const char *p = json;
  while (*p && *p != '{') p++;
  if (*p != '{') return nullptr;
  p++;

  while (*p) {
    while (*p == ' ' || *p == '\t' || *p == ',') p++;
    if (*p == '}' || *p == '\0') break;
    if (*p != '"') {
      p++;
      continue;
    }
    p++;
    const char *kStart = p;
    while (*p && *p != '"') {
      if (*p == '\\' && *(p + 1)) p++;
      p++;
    }
    size_t kLen = (size_t)(p - kStart);
    if (*p == '"') p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == ':') {
      p++;
      while (*p == ' ' || *p == '\t') p++;
      if (kLen == keyLen && strncmp_P(kStart, keyP, keyLen) == 0) {
        return p;
      }
      if (*p == '"') {
        p++;
        while (*p && *p != '"') {
          if (*p == '\\' && *(p + 1)) p++;
          p++;
        }
        if (*p == '"') p++;
      } else {
        while (*p && *p != ',' && *p != '}') p++;
      }
    }
  }
  return nullptr;
}

bool jsonGetString(const char *json, const char *keyP, char *out, size_t outSize) {
  const char *v = findJsonValuePtr(json, keyP);
  if (!v || *v != '"' || outSize == 0) return false;
  v++;
  size_t idx = 0;
  while (*v && *v != '"' && idx + 1 < outSize) {
    if (*v == '\\' && *(v + 1)) v++;
    out[idx++] = *v++;
  }
  out[idx] = '\0';
  return true;
}

bool jsonGetFloat(const char *json, const char *keyP, float &out) {
  const char *v = findJsonValuePtr(json, keyP);
  return v ? parseFloatSimple(v, out) : false;
}

bool jsonGetLong(const char *json, const char *keyP, long &out) {
  const char *v = findJsonValuePtr(json, keyP);
  return v ? parseLongSimple(v, out) : false;
}

bool jsonGetBool(const char *json, const char *keyP, bool &out) {
  const char *v = findJsonValuePtr(json, keyP);
  if (!v) return false;
  if (strncmp_P(v, PSTR("true"), 4) == 0) {
    out = true;
    return true;
  }
  if (strncmp_P(v, PSTR("false"), 5) == 0) {
    out = false;
    return true;
  }
  long num = 0;
  if (!parseLongSimple(v, num)) return false;
  out = (num != 0);
  return true;
}

__attribute__((noinline)) void logParamFloat(const char *nameP, float val, uint8_t dec) {
  if (!logBegin(PSTR("info"))) return;
  bool tick = usbSerialClientActive;
  txStrP(PSTR("[PARAM] "), tick);
  txStrP(nameP, tick);
  txStrP(PSTR(" = "), tick);
  txFixed(val, dec, tick);
  logEnd();
}

/**
 * @brief USB 시리얼 JSON/텍스트 공통 명령 처리기
 */
__attribute__((noinline)) void executeCommandLine(const char *line, bool isJson) {
  char cmd[24] = "";
  if (isJson) {
    usbSerialClientActive = true;
    lastUsbClientSeenMs = millis();
    if (!jsonGetString(line, PSTR("cmd"), cmd, sizeof(cmd))) {
      return;
    }
  } else {
    strncpy(cmd, line, sizeof(cmd) - 1);
    cmd[sizeof(cmd) - 1] = '\0';
  }

  if (strcmp_P(cmd, PSTR("ping")) == 0) {
    return;
  } else if (strcmp_P(cmd, PSTR("disconnect_usb")) == 0) {
    usbSerialClientActive = false;
    if (webSimEnabled) resetWebSimState();
    return;
  } else if (strcmp_P(cmd, PSTR("get_config")) == 0) {
    configSyncRequested = true;
    return;
  } else if (strcmp_P(cmd, PSTR("confirm_boot")) == 0 ||
             strcmp_P(cmd, PSTR("boot")) == 0 ||
             strcmp_P(cmd, PSTR("b")) == 0) {
    if (!isCalibratingNow && systemState != STATE_RUNNING) {
      webBootConfirmRequested = true;
    }
    return;
  } else if (strcmp_P(cmd, PSTR("cancel_calib")) == 0) {
    if (isCalibratingNow) calibAbortRequested = true;
    return;
  } else if (strcmp_P(cmd, PSTR("toggle_pause")) == 0) {
    if (isCalibratingNow) {
      calibAbortRequested = true;
    } else if (systemState == STATE_RUNNING) {
      pauseToggleRequested = true;
    }
    return;
  } else if (strcmp_P(cmd, PSTR("start_calib")) == 0 || strcmp_P(cmd, PSTR("restart_calib")) == 0) {
    if (isCalibratingNow) {
      logMsgP(PSTR("warn"), PSTR("[CALIB] 보정 진행 중입니다. 먼저 중단하세요."));
    } else {
      restartCalibRequested = true;
    }
    return;
  } else if (strcmp_P(cmd, PSTR("use_saved_nvs")) == 0) {
    if (isCalibratingNow) {
      logMsgP(PSTR("warn"), PSTR("[CALIB] 보정 진행 중입니다."));
    } else {
      useSavedNvsRequested = true;
    }
    return;
  } else if (strcmp_P(cmd, PSTR("goto_stage")) == 0) {
    if (isCalibratingNow) {
      logMsgP(PSTR("warn"), PSTR("[CALIB] 보정 진행 중입니다."));
    } else if (isJson) {
      long st = -1;
      if (jsonGetLong(line, PSTR("stage"), st) && st >= 0 && st <= 5) {
        gotoStageRequested = (int8_t)st;
      }
    }
    return;
  } else if (strcmp_P(cmd, PSTR("save_nvs")) == 0) {
    saveNvsRequested = true;
    return;
  } else if (!isJson) {
    return;
  }

  float fVal = 0.0f;
  struct FloatParamSpec {
    const char *cmdP;
    const char *nameP;
    float *target;
    float lo;
    float hi;
    uint8_t dec;
  };
  static const char pCmd0[] PROGMEM = "set_alpha";
  static const char pCmd1[] PROGMEM = "set_max_step";
  static const char pCmd2[] PROGMEM = "set_exp_k";
  static const char pCmd3[] PROGMEM = "set_gamma";
  static const char pNam0[] PROGMEM = "EMA alpha";
  static const char pNam1[] PROGMEM = "max_step";
  static const char pNam2[] PROGMEM = "exp_k";
  static const char pNam3[] PROGMEM = "gamma";
  static const FloatParamSpec floatParams[] PROGMEM = {
      {pCmd0, pNam0, &config.ema_alpha, 0.05f, 0.95f, 2},
      {pCmd1, pNam1, &config.max_step_alpha, 1.0f, 90.0f, 1},
      {pCmd2, pNam2, &config.exp_curve_k, 0.1f, 8.0f, 2},
      {pCmd3, pNam3, &config.coupling_gamma, 0.0f, 1.0f, 2},
  };
  for (uint8_t i = 0; i < 4; i++) {
    FloatParamSpec spec;
    memcpy_P(&spec, &floatParams[i], sizeof(spec));
    if (strcmp_P(cmd, spec.cmdP) == 0) {
      if (jsonGetFloat(line, PSTR("val"), fVal)) {
        *spec.target = clampF32(fVal, spec.lo, spec.hi);
        logParamFloat(spec.nameP, *spec.target, spec.dec);
      }
      return;
    }
  }
  if (strcmp_P(cmd, PSTR("set_stall_params")) == 0) {
    long lVal = 0;
    if (jsonGetLong(line, PSTR("safe"), lVal)) {
      config.stall_safe_demand = (uint8_t)constrain(lVal, 30L, 175L);
    }
    if (jsonGetLong(line, PSTR("cutoff"), lVal)) {
      config.stall_cutoff_demand = (uint8_t)constrain(lVal, (long)config.stall_safe_demand, 180L);
    }
    if (jsonGetLong(line, PSTR("ms"), lVal)) {
      config.stall_protect_ms = (uint32_t)constrain(lVal, 500L, 30000L);
    }
    if (logBegin(PSTR("info"))) {
      bool tick = usbSerialClientActive;
      txStrP(PSTR("[PARAM] Stall cut="), tick);
      txUInt(config.stall_cutoff_demand, tick);
      txStrP(PSTR("°, safe="), tick);
      txUInt(config.stall_safe_demand, tick);
      txStrP(PSTR("°, ms="), tick);
      txUInt(config.stall_protect_ms, tick);
      logEnd();
    }
  } else if (strcmp_P(cmd, PSTR("set_sim")) == 0) {
    bool en = false;
    jsonGetBool(line, PSTR("enable"), en);
    if (en) {
      if (systemState != STATE_RUNNING) {
        logMsgP(PSTR("warn"), PSTR("[SIM] 실행 모드(6단계) 진입 후 사용 가능합니다."));
        webSimEnabled = false;
        configSyncRequested = true;
        return;
      }
      long pVal = 0;
      bool bVal = false;
      if (jsonGetLong(line, PSTR("p1"), pVal)) {
        webSimPressure[MOTOR_OUTER_IDX] = (uint16_t)constrain(pVal, 0L, (long)ADC_MAX_INT);
      }
      if (jsonGetBool(line, PSTR("b1"), bVal)) {
        webSimBlock[MOTOR_OUTER_IDX] = bVal;
      }
#if NUM_MOTORS >= 2
      if (jsonGetLong(line, PSTR("p2"), pVal)) {
        webSimPressure[MOTOR_BASE_IDX] = (uint16_t)constrain(pVal, 0L, (long)ADC_MAX_INT);
      }
      if (jsonGetBool(line, PSTR("b2"), bVal)) {
        webSimBlock[MOTOR_BASE_IDX] = bVal;
      }
#endif
      webSimEnabled = true;
    } else {
      resetWebSimState();
    }
  }
}

/**
 * @brief USB 시리얼 명령 처리
 */
void pollUsbSerialCommands() {
  static bool inRxDispatch = false;
  if (inRxDispatch) return;
  captureSerialRxBytes();
  if (!serialRxLineReady) return;

  inRxDispatch = true;
  char *start = serialRxBuf;
  while (*start == ' ' || *start == '\t') start++;
  size_t len = strlen(start);
  while (len > 0 && (start[len - 1] == ' ' || start[len - 1] == '\t')) start[--len] = '\0';
  if (len > 0) {
    executeCommandLine(start, start[0] == '{');
  }
  serialRxLen = 0;
  serialRxLineReady = false;
  inRxDispatch = false;
}

// [UNO 전환: WebSocket 콜백 비활성화]
// void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) { ... }
// void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, ...) { ... }

void serviceTransports() {
  pollUsbSerialCommands();
  if (configSyncRequested) {
    configSyncRequested = false;
    broadcastConfig();
    broadcastTelemetry();
  }
}

void setup() {
  // [UNO 전환: ESP32 Serial 버퍼 API / Wi-Fi 초기화 비활성화]
  // Serial.setRxBufferSize(512);
  // Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(150);
  txStrP(PSTR("\r\n==========================================\r\n  Sixth Finger Controller (Uno, "), false);
  txUInt(NUM_MOTORS, false);
  txStrP(PSTR("ch, 1:1:1 LUT)\r\n==========================================\r\n"), false);

  // [UNO 전환: ESP32 12-bit ADC 설정 비활성화 (Uno 기본 10-bit 0~1023, 5.0V 사용)]
  // analogReadResolution(12);
  // analogSetAttenuation(ADC_11db);

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);

  for (int i = 0; i < NUM_MOTORS; i++) {
    pinMode(FLEX_PINS[i], INPUT);
    pinMode(FSR_PINS[i], INPUT);
    calibrator[i].configure(FLEX_PINS[i], (uint8_t)(i + 1));

    // [UNO 전환: ESP32Servo 타이머 할당/주파수 설정 비활성화]
    // ESP32PWM::allocateTimer(i);
    // fingerServo[i].setPeriodHertz(50);
    fingerServo[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
  }
  setAllServosZero(false);

  bool hasSaved = loadSettings();

  // [UNO 전환: LittleFS 및 Wi-Fi SoftAP 웹서버 비활성화]
  // LittleFS.begin(true);
  // WiFi.mode(WIFI_AP);
  // WiFi.softAP("Sixth-Finger-AP", "", WIFI_AP_CHANNEL);
  // ws.onEvent(onWsEvent);
  // server.addHandler(&ws);
  // server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  // server.begin();

  systemState = STATE_WAIT_ZERO;
  updateStateStatusMessage();

  txStrP(PSTR("[INIT] Servo 0deg (D9/D10 Timer1 50Hz)\r\n"), false);
  txStrP(hasSaved ? PSTR("[INIT] EEPROM LUT Ready.\r\n") : PSTR("[INIT] No EEPROM LUT.\r\n"), false);

  // Optiboot 종료 직후 웹 대시보드에 즉시 config 프레임 송신
  broadcastConfig(true);
  lastControlTime = millis();
}

void handleBootConfirmInWaitState() {
  bool stepOk = false;
  switch (systemState) {
  case STATE_WAIT_ZERO:
    if (runZeroCalibration()) {
#if NUM_MOTORS >= 2
      systemState = STATE_WAIT_M2_SWEEP;
#else
      systemState = STATE_WAIT_M1_SWEEP;
#endif
      stepOk = true;
    }
    break;

  case STATE_WAIT_M2_SWEEP:
#if NUM_MOTORS >= 2
    if (runMotorSweep(MOTOR_BASE_IDX)) {
      systemState = STATE_WAIT_M1_SWEEP;
      stepOk = true;
    }
#else
    systemState = STATE_WAIT_M1_SWEEP;
    stepOk = true;
#endif
    break;

  case STATE_WAIT_M1_SWEEP:
    if (runMotorSweep(MOTOR_OUTER_IDX)) {
      systemState = STATE_WAIT_FSR1;
      stepOk = true;
    }
    break;

  case STATE_WAIT_FSR1:
    if (runFsrCalibration(MOTOR_OUTER_IDX)) {
#if NUM_MOTORS >= 2
      systemState = STATE_WAIT_FSR2;
#else
      systemState = STATE_WAIT_RUN;
#endif
      stepOk = true;
    }
    break;

  case STATE_WAIT_FSR2:
#if NUM_MOTORS >= 2
    if (runFsrCalibration(MOTOR_BASE_IDX)) {
      systemState = STATE_WAIT_RUN;
      stepOk = true;
    }
#else
    systemState = STATE_WAIT_RUN;
    stepOk = true;
#endif
    break;

  case STATE_WAIT_RUN:
    if (allMotorsReady()) {
      setAllServosZero();
      isPaused = false;
      digitalWrite(STATUS_LED_PIN, HIGH);
      systemState = STATE_RUNNING;
      stepOk = true;
      logMsgP(PSTR("info"), PSTR("[RUN] 1:1:1 양방향 LUT 정상 구동 시작!"));
    } else {
      logMsgP(PSTR("warn"), PSTR("[RUN] 미보정 채널 있음"));
      systemState = STATE_WAIT_ZERO;
      stepOk = true;
    }
    break;

  case STATE_RUNNING:
    break;
  }

  if (stepOk) {
    updateStateStatusMessage();
  } else {
    isWaitingBootConfirm = (systemState != STATE_RUNNING && !isCalibratingNow);
    if (calibStatusMsg[0] == '\0') {
      updateStateStatusMessage();
    }
  }
  broadcastConfig();
  broadcastTelemetry();
  lastControlTime = millis();
}

/**
 * @brief 20ms(50Hz) 제어 및 센서 갱신 루프
 */
__attribute__((noinline)) void runControlTickIfDue(bool quietLogs) {
  unsigned long now = millis();
  if (now - lastControlTime < CONTROL_INTERVAL_MS) {
    return;
  }
  lastControlTime = now;
  inControlStep = true;

  updateLocalFsrPressure();
  updateFlexReadings();

  if (systemState != STATE_RUNNING) {
    for (int i = 0; i < NUM_MOTORS; i++) {
      servoTargetAngle[i] = 0;
      desiredServoAngle[i] = 0;
      desiredAngle[i] = 0;
      angleDemand[i] = 0;
      appliedAlpha[i] = 0;
      rawPureAlpha[i] = 0;
      fingerServo[i].write(0);
    }
  } else if (!allMotorsReady()) {
    setAllServosZero();
    systemState = STATE_WAIT_ZERO;
    updateStateStatusMessage();
    if (!quietLogs) broadcastConfig();
  } else if (!isPaused) {
    for (int i = 0; i < NUM_MOTORS; i++) {
      uint16_t activePressure = webSimEnabled ? webSimPressure[i] : currentPressure[i];

      uint8_t prevDesired = desiredServoAngle[i];
      if (activePressure == 0) {
        isFlexingDir[i] = false;
        prevDirPressure[i] = 0;
        desiredServoAngle[i] = 0;
      } else {
        if (isFlexingDir[i]) {
          if (activePressure > prevDirPressure[i]) {
            prevDirPressure[i] = activePressure;
          } else if (activePressure + FSR_DIR_HYSTERESIS < prevDirPressure[i]) {
            isFlexingDir[i] = false;
            prevDirPressure[i] = activePressure;
          }
        } else {
          if (activePressure < prevDirPressure[i]) {
            prevDirPressure[i] = activePressure;
          } else if (activePressure > prevDirPressure[i] + FSR_DIR_HYSTERESIS) {
            isFlexingDir[i] = true;
            prevDirPressure[i] = activePressure;
          }
        }
        uint8_t mappedServo = calibrator[i].mapPressureToServoAngle(activePressure, isFlexingDir[i]);
        if (isFlexingDir[i] && mappedServo < prevDesired) {
          mappedServo = prevDesired;
        } else if (!isFlexingDir[i] && mappedServo > prevDesired) {
          mappedServo = prevDesired;
        }
        desiredServoAngle[i] = mappedServo;
      }
      desiredAngle[i] = calibrator[i].getTargetFingerAngle(desiredServoAngle[i], isFlexingDir[i]);

      int16_t servoErr = (int16_t)desiredServoAngle[i] - (int16_t)servoTargetAngle[i];
      angleDemand[i] = servoErr;

      int16_t span = (int16_t)calibrator[i].p.flexLimitAngle;
      if (span < 10) span = 10;
      int16_t effectiveDemand = (int16_t)constrain(
          (int)(((int32_t)servoErr * 180L) / span), -180, 180);

      int16_t fingerErr = (int16_t)desiredAngle[i] - (int16_t)currentAngle[i];
      int16_t effFingerErr = (int16_t)constrain(
          (int)(((int32_t)fingerErr * 180L) / span), -180, 180);

      if (flexSensorValid[i] && calibrator[i].hasReliableStallFeedback() &&
          abs(effFingerErr) > (int16_t)config.stall_cutoff_demand) {
        if (highDemandStartTime[i] == 0) {
          highDemandStartTime[i] = now;
        } else if (now - highDemandStartTime[i] >= config.stall_protect_ms) {
          if (!isStallProtected[i]) {
            isStallProtected[i] = true;
            if (quietLogs) {
              deferredStallLogMask |= (uint8_t)(1U << i);
            } else {
              logChTagP(PSTR("warn"), PSTR("[STALL #"), i, PSTR("] 과부하 제한 발동"));
            }
          }
          int16_t sign = (effectiveDemand >= 0) ? 1 : -1;
          if (abs(effectiveDemand) > (int16_t)config.stall_safe_demand) {
            effectiveDemand = sign * (int16_t)config.stall_safe_demand;
          }
        }
      } else {
        if (isStallProtected[i]) {
          if (quietLogs) {
            deferredStallLogMask |= (uint8_t)(1U << (i + 2));
          } else {
            logChTagP(PSTR("info"), PSTR("[STALL #"), i, PSTR("] 과부하 보호 해제"));
          }
        }
        highDemandStartTime[i] = 0;
        isStallProtected[i] = false;
      }

      int16_t step = computeExponentialAlpha(effectiveDemand);
      if (servoErr > 0 && step > servoErr) step = servoErr;
      if (servoErr < 0 && step < servoErr) step = servoErr;
      rawPureAlpha[i] = step;
    }

    int16_t alpha1 = rawPureAlpha[MOTOR_OUTER_IDX];
    appliedAlpha[MOTOR_OUTER_IDX] = alpha1;
    int16_t nextServo1 = (int16_t)servoTargetAngle[MOTOR_OUTER_IDX] + alpha1;
    servoTargetAngle[MOTOR_OUTER_IDX] = (uint8_t)constrain(
        nextServo1, 0, (int16_t)calibrator[MOTOR_OUTER_IDX].p.flexLimitAngle);

#if NUM_MOTORS >= 2
    uint16_t activeP2 = webSimEnabled ? webSimPressure[MOTOR_BASE_IDX] : currentPressure[MOTOR_BASE_IDX];
    int16_t couplingComp = (int16_t)roundf(config.coupling_gamma * (float)alpha1);
    if (activeP2 == 0 && desiredServoAngle[MOTOR_BASE_IDX] == 0 &&
        servoTargetAngle[MOTOR_BASE_IDX] == 0) {
      couplingComp = 0;
    }
    int16_t alpha2 = rawPureAlpha[MOTOR_BASE_IDX] - couplingComp;
    if (desiredServoAngle[MOTOR_BASE_IDX] == 0 && alpha2 > 0) {
      alpha2 = 0;
    }
    appliedAlpha[MOTOR_BASE_IDX] = alpha2;
    int16_t nextServo2 = (int16_t)servoTargetAngle[MOTOR_BASE_IDX] + alpha2;
    servoTargetAngle[MOTOR_BASE_IDX] = (uint8_t)constrain(
        nextServo2, 0, (int16_t)calibrator[MOTOR_BASE_IDX].p.flexLimitAngle);
#endif

    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].write(servoTargetAngle[i]);
    }
  }

  inControlStep = false;
}

void loop() {
  unsigned long now = millis();
  serviceTransports();

  if (usbSerialClientActive && (now - lastUsbClientSeenMs > USB_CLIENT_TIMEOUT_MS)) {
    usbSerialClientActive = false;
  }
  if (webSimEnabled && !usbSerialClientActive) {
    resetWebSimState();
  }

  if (saveNvsRequested) {
    saveNvsRequested = false;
    saveSettings();
    broadcastConfig();
  }

  if (restartCalibRequested) {
    restartCalibRequested = false;
    resetWebSimState();
    if (isPaused) togglePauseState();
    setAllServosZero();
    systemState = STATE_WAIT_ZERO;
    updateStateStatusMessage();
    logMsgP(PSTR("calib"), PSTR("[CALIB] 처음(영점 대기)부터 다시 시작합니다."));
    broadcastConfig();
    broadcastTelemetry();
  }

  if (useSavedNvsRequested) {
    useSavedNvsRequested = false;
    if (allMotorsReady()) {
      resetWebSimState();
      if (isPaused) togglePauseState();
      setAllServosZero();
      systemState = STATE_WAIT_RUN;
      updateStateStatusMessage();
      logMsgP(PSTR("info"), PSTR("[EEPROM] 저장된 LUT 확인 -> 실행 대기 이동"));
    } else {
      msgClear();
      msgStrP(PSTR("[안내] 저장된 EEPROM LUT 없음 (1단계 진행 필요)"));
      logMsgP(PSTR("warn"), PSTR("[EEPROM] 저장된 LUT 없음"));
    }
    broadcastConfig();
    broadcastTelemetry();
  }

  if (gotoStageRequested >= 0) {
    int8_t st = gotoStageRequested;
    gotoStageRequested = -1;
    resetWebSimState();
    if (isPaused) togglePauseState();
    setAllServosZero();
    if (st == 5 && !allMotorsReady()) {
      logMsgP(PSTR("warn"), PSTR("[STAGE] 모든 캘리브레이션 완료 필요"));
    } else {
      systemState = (SystemState)st;
      updateStateStatusMessage();
      logMsgP(PSTR("calib"), PSTR("[STAGE] 단계 이동 완료"));
    }
    broadcastConfig();
    broadcastTelemetry();
  }

  if (systemState != STATE_RUNNING) {
    BootBtnEvent btnEvt = pollBootButtonEvent(systemState != STATE_WAIT_RUN);
    if (btnEvt == BTN_EVT_LONG) {
      useSavedNvsRequested = true;
    } else if (btnEvt == BTN_EVT_SHORT || webBootConfirmRequested) {
      webBootConfirmRequested = false;
      handleBootConfirmInWaitState();
      return;
    }
  } else {
    if (consumeBootButtonPress() || pauseToggleRequested) {
      pauseToggleRequested = false;
      togglePauseState();
      broadcastTelemetry();
    }
  }

  runControlTickIfDue(false);

  if (deferredStallLogMask != 0) {
    uint8_t mask = deferredStallLogMask;
    deferredStallLogMask = 0;
    for (int i = 0; i < NUM_MOTORS; i++) {
      if (mask & (1U << i)) {
        logChTagP(PSTR("warn"), PSTR("[STALL #"), i, PSTR("] 과부하 제한 발동"));
      }
      if (mask & (1U << (i + 2))) {
        logChTagP(PSTR("info"), PSTR("[STALL #"), i, PSTR("] 과부하 보호 해제"));
      }
    }
  }

  static unsigned long lastTelemetryTime = 0;
  if (now - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = now;
    broadcastTelemetry();
  }

  static unsigned long lastSerialAdcTime = 0;
  if (!isCalibratingNow && !usbSerialClientActive && (now - lastSerialAdcTime >= 1000UL)) {
    lastSerialAdcTime = now;
    txStrP(PSTR("[S="), false);
    txUInt(systemState, false);
    txStrP(PSTR("] F1="), false);
    txUInt(rawFsrAdc[0], false);
    txChr('/', false);
    txUInt(currentPressure[0], false);
    txStrP(PSTR(" X1="), false);
    txUInt(rawFlexAdc[0], false);
    txChr('(', false);
    txUInt(currentAngle[0], false);
    txStrP(PSTR("->S"), false);
    txUInt(servoTargetAngle[0], false);
    txChr(')', false);
#if NUM_MOTORS >= 2
    txStrP(PSTR(" | F2="), false);
    txUInt(rawFsrAdc[1], false);
    txChr('/', false);
    txUInt(currentPressure[1], false);
    txStrP(PSTR(" X2="), false);
    txUInt(rawFlexAdc[1], false);
    txChr('(', false);
    txUInt(currentAngle[1], false);
    txStrP(PSTR("->S"), false);
    txUInt(servoTargetAngle[1], false);
    txChr(')', false);
#endif
    txStrP(PSTR("\r\n"), false);
  }
}
