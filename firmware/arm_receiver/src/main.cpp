/**
 * @file main.cpp
 * @brief 팔 구동부 통합 제어기 (Unified Forearm Actuator & Server) - ESP32 DevKitC V4
 * @details 1. 단일 ESP32 보드에서 서보모터(GPIO 18, 19), 플렉스 센서(GPIO 35, 34),
 *             FSR 압력 센서(GPIO 32, 33)를 직접 처리
 *          2. 아크코사인(arccos) LUT 제거: 반드시 캘리브레이션 완료된 1:1:1 양방향 LUT로만 구동
 *          3. 부팅 직후 진행 순서:
 *             (a) 모든 서보 0° 지정 -> (b) 영점 저장 대기 -> (c) BOOT + 1초 후 FSR/플렉스 영점 저장
 *             -> (d) 2번 모터 한계 탐색 대기 -> (e) BOOT + 1초 후 0.5초/1° 양방향(0->max->0) 스윕
 *             -> (f) 1번 모터 한계 탐색 대기 -> (g) BOOT + 1초 후 동일 스윕
 *             -> (h) 1번 FSR 캘리브레이션 대기 -> (i) BOOT + 1초 후 t=0~t_0 측정 및 1:1:1 LUT 생성(NVS 즉시 저장)
 *             -> (j) 2번 FSR 캘리브레이션 대기 -> (k) BOOT + 1초 후 동일 진행(NVS 즉시 저장)
 *             -> (l) 실행 대기 -> (m) BOOT 누르면 1:1:1 양방향 LUT 기반 구동 시작
 *          4. FSR은 항상 짧은 시간 내 다중 샘플링 기하평균(Geometric Mean)으로 측정
 *          5. Wi-Fi SoftAP WebSocket + USB Web Serial 양방향 제어 완벽 지원
 */

#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <math.h>
#include <stdarg.h>

#include "lut_calibrator.h"
#include "protocol.h"

SET_LOOP_TASK_STACK_SIZE(16384);

// 핀 정의 (Wi-Fi SoftAP 공존 시 충돌 없는 ADC1 전용 핀만 사용)
#define SERVO_PIN_1 18   // 1번 서보모터 신호 핀 (바깥쪽 1, 2번 마디 구동)
#define SERVO_PIN_2 19   // 2번 서보모터 신호 핀 (손날 쪽 3번 마디 구동)
#define FLEX_PIN_1 35    // 1번 플렉스 센서 핀 (1, 2번 마디 각도 측정, ADC1_CH7, 20kΩ 풀다운)
#define FLEX_PIN_2 34    // 2번 플렉스 센서 핀 (3번 마디 각도 측정, ADC1_CH6, 20kΩ 풀다운)
#define FSR_PIN_1 32     // 1번 FSR 센서 핀 (바깥쪽 1, 2번 마디 제어용, ADC1_CH4, 1kΩ 풀다운)
#define FSR_PIN_2 33     // 2번 FSR 센서 핀 (손날 쪽 3번 마디 제어용, ADC1_CH5, 1kΩ 풀다운)
#define BOOT_BTN_PIN 0   // 내장 BOOT 버튼 (GPIO 0, Active LOW)
#define STATUS_LED_PIN 2 // 상태 표시용 내장 LED (GPIO 2)

#if NUM_MOTORS >= 2
const uint8_t SERVO_PINS[NUM_MOTORS] = {SERVO_PIN_1, SERVO_PIN_2};
const uint8_t FLEX_PINS[NUM_MOTORS] = {FLEX_PIN_1, FLEX_PIN_2};
const uint8_t FSR_PINS[NUM_MOTORS] = {FSR_PIN_1, FSR_PIN_2};
const char *NVS_PREFIX[NUM_MOTORS] = {"m1_", "m2_"};
#else
const uint8_t SERVO_PINS[NUM_MOTORS] = {SERVO_PIN_1};
const uint8_t FLEX_PINS[NUM_MOTORS] = {FLEX_PIN_1};
const uint8_t FSR_PINS[NUM_MOTORS] = {FSR_PIN_1};
const char *NVS_PREFIX[NUM_MOTORS] = {"m1_"};
#endif

// 서보 펄스 폭 설정 (PDI-6221MG: 500us ~ 2500us)
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// 제어 주기 및 캘리브레이션 상수
#define CONTROL_INTERVAL_MS 20        // 서보 제어 루프 주기 (20ms, 50Hz)
#define FSR_GEO_SAMPLES 16            // 기하평균 계산용 단시간 다중 샘플링 횟수 (<1ms)
#define ZERO_SAMPLE_COUNT 40          // 영점 측정 반복 횟수 (40 * 10ms = 0.4초)
#define FSR_CALIB_INTERVAL_MS 10      // FSR 캘리브레이션 샘플링 주기 (10ms, 100Hz)
#define FSR_CALIB_MAX_SAMPLES 1200    // 최대 12초 기록 버퍼
#define FSR_START_THRESH 25           // FSR 증가 시작(t=0) 판정 임계값 (영점 차감 후 ADC)
#define FSR_RUNTIME_DEADZONE 15       // 실행 시 영점 부근 미세 노이즈 차단 데드존
#define FSR_DIR_HYSTERESIS 20         // 상승/하강 방향 전환 히스테리시스
#define CALIB_BOOT_DELAY_MS 1000      // BOOT 버튼 누른 후 1초 뒤 캘리브레이션 시작
#define USB_CLIENT_TIMEOUT_MS 8000    // USB 웹 시리얼 연결 유지 타임아웃 (8초)
#define DEFAULT_STALL_PROTECT_MS 5000 // 과부하 지속 허용 기본 시간 (5초)
#define DEFAULT_STALL_CUTOFF 150      // 과부하 감지 커트라인 기본 요구치 (150도)
#define DEFAULT_STALL_SAFE_HOLD 140   // 과부하 시 안전 유지 기본 요구치 (140도)
#define BTN_DEBOUNCE_MS 250           // 버튼 채터링 방지 디바운스 시간 (250ms)
#define TELEMETRY_INTERVAL_MS 100     // 웹소켓/USB 실시간 데이터 전송 주기 (10Hz)

// 시스템 상태 머신 (요구된 부팅 후 순차 진행 흐름)
enum SystemState : uint8_t {
  STATE_WAIT_ZERO = 0,     // b. FSR, 플렉스 센서 영점 저장 대기
  STATE_WAIT_M2_SWEEP = 1, // d. 2번 모터 한계 탐색 대기
  STATE_WAIT_M1_SWEEP = 2, // f. 1번 모터 한계 탐색 대기
  STATE_WAIT_FSR1 = 3,     // h. 1번 FSR 캘리브레이션 대기
  STATE_WAIT_FSR2 = 4,     // j. 2번 FSR 캘리브레이션 대기
  STATE_WAIT_RUN = 5,      // l. 실행 대기
  STATE_RUNNING = 6        // m. 실행 중
};

// 전역 객체
Servo fingerServo[NUM_MOTORS];
LutCalibrator calibrator[NUM_MOTORS];
Preferences prefs;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// 런타임 설정 파라미터
DeviceConfig config = {
    .ema_alpha = 0.25f,
    .max_step_alpha = 35.0f,
    .exp_curve_k = 2.5f,
    .coupling_gamma = 0.25f,
    .stall_cutoff_demand = DEFAULT_STALL_CUTOFF,
    .stall_safe_demand = DEFAULT_STALL_SAFE_HOLD,
    .stall_protect_ms = DEFAULT_STALL_PROTECT_MS,
#if NUM_MOTORS >= 2
    .fsr_max_pressure = {DEFAULT_PRESSURE_MAX, DEFAULT_PRESSURE_MAX},
    .extend_limit_angle = {0, 0},
    .flex_limit_angle = {0, 0}
#else
    .fsr_max_pressure = {DEFAULT_PRESSURE_MAX},
    .extend_limit_angle = {0},
    .flex_limit_angle = {0}
#endif
};

// 채널별 센서 및 제어 변수
volatile uint16_t currentPressure[NUM_MOTORS] = {0};
float filteredPressure[NUM_MOTORS] = {0.0f};
uint16_t fsrZeroOffset[NUM_MOTORS] = {0};
uint16_t rawFsrAdc[NUM_MOTORS] = {0};
uint16_t rawFlexAdc[NUM_MOTORS] = {0};
bool flexSensorValid[NUM_MOTORS] = {false};

uint8_t desiredAngle[NUM_MOTORS] = {0};      // 목표 실제 손가락 각도
uint8_t desiredServoAngle[NUM_MOTORS] = {0}; // 1:1:1 LUT 목표 서보 각도
uint8_t currentAngle[NUM_MOTORS] = {0};      // 플렉스 센서 기반 현재 실제 손가락 각도
uint8_t servoTargetAngle[NUM_MOTORS] = {0};  // 현재 서보모터 지령 각도
int16_t angleDemand[NUM_MOTORS] = {0};       // 서보 각도 오차 (desiredServoAngle - servoTargetAngle)
int16_t appliedAlpha[NUM_MOTORS] = {0};      // 이번 주기 적용 변화량
int16_t rawPureAlpha[NUM_MOTORS] = {0};      // 전향 보상 전 순수 지수함수 변화량
bool isFlexingDir[NUM_MOTORS] = {true};      // 와이어 유격 보상 방향 (true: 0->max, false: max->0)
uint16_t prevDirPressure[NUM_MOTORS] = {0};

// 시스템 상태 및 비동기 웹 명령 플래그
SystemState systemState = STATE_WAIT_ZERO;
bool isPaused = false;
bool isCalibratingNow = false;
bool isWaitingBootConfirm = true;
char calibStatusMsg[256] = "";
int activeSweepMotorIdx = -1;

volatile bool webBootConfirmRequested = false;
volatile bool calibAbortRequested = false;
volatile bool pauseToggleRequested = false;
volatile bool restartCalibRequested = false;
volatile bool useSavedNvsRequested = false;
volatile int gotoStageRequested = -1;
volatile bool saveNvsRequested = false;
volatile bool webSimEnabled = false;
volatile uint16_t webSimPressure[NUM_MOTORS] = {0};
volatile bool webSimBlock[NUM_MOTORS] = {false};

// USB 시리얼 및 WebSocket 비동기 브리지 버퍼 (모든 JSON 직렬화는 loopTask 전용)
bool usbSerialClientActive = false;
unsigned long lastUsbClientSeenMs = 0;
char serialRxBuf[384] = "";
size_t serialRxLen = 0;
bool serialRxOverflow = false;

volatile bool configSyncRequested = false;
volatile uint32_t wsConnectedClientId = 0;
volatile bool wsConnectLogPending = false;
static portMUX_TYPE wsCmdMux = portMUX_INITIALIZER_UNLOCKED;
#define WS_CMD_RING_SIZE 4
static char pendingWsCmdRing[WS_CMD_RING_SIZE][256];
volatile uint8_t wsCmdHead = 0;
volatile uint8_t wsCmdTail = 0;

static StaticJsonDocument<2048> txJsonDoc;
static char txJsonBuf[2048];
static StaticJsonDocument<384> logJsonDoc;
static char logJsonBuf[448];

// 물리 BOOT 버튼 디바운싱
bool lastBtnState = HIGH;
unsigned long lastBtnPressTime = 0;

// 안전 타이머
unsigned long highDemandStartTime[NUM_MOTORS] = {0};
bool isStallProtected[NUM_MOTORS] = {false};
unsigned long lastControlTime = 0;

// 전방 선언
void broadcastConfig();
void broadcastTelemetry();
void saveSettings();
void pollUsbSerialCommands();
void serviceTransports();
void updateStateStatusMessage();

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
 * @brief 모든 서보를 0도로 안전하게 복귀
 */
void setAllServosZero() {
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
    fingerServo[i].write(0);
  }
}

/**
 * @brief USB 웹 시리얼 브리지(@JSON: 프레임)로 JSON 문자열 송신 (힙 할당 없음)
 */
void sendUsbJson(const char *jsonStr) {
  Serial.write("@JSON:", 6);
  Serial.println(jsonStr);
}

/**
 * @brief 시리얼 모니터 및 웹 대시보드 터미널(Wi-Fi/USB)로 시스템 로그 동시 전송
 */
__attribute__((noinline)) void sendSysLog(const char *level, const char *fmt, ...) {
  static char msgBuf[240];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msgBuf, sizeof(msgBuf), fmt, args);
  va_end(args);

  Serial.println(msgBuf);

  if (ws.count() > 0 || usbSerialClientActive) {
    logJsonDoc.clear();
    logJsonDoc["type"] = "log";
    logJsonDoc["level"] = level;
    logJsonDoc["msg"] = msgBuf;
    size_t n = serializeJson(logJsonDoc, logJsonBuf, sizeof(logJsonBuf));
    if (ws.count() > 0) {
      ws.textAll(logJsonBuf, n);
    }
    if (usbSerialClientActive) {
      sendUsbJson(logJsonBuf);
    }
  }
}

/**
 * @brief FSR 센서 매우 짧은 시간 내 다중 샘플링 후 기하평균(Geometric Mean) 반환
 */
uint16_t readFsrAdcGeometric(int ch) {
  float sumLog = 0.0f;
  int nonZeroCount = 0;
  for (int i = 0; i < FSR_GEO_SAMPLES; i++) {
    int v = analogRead(FSR_PINS[ch]);
    if (v > 0) {
      nonZeroCount++;
    }
    sumLog += log1pf((float)v);
  }
  if (nonZeroCount == 0) {
    return 0;
  }
  float geo = expm1f(sumLog / (float)FSR_GEO_SAMPLES);
  return (uint16_t)constrain((int)roundf(geo), 0, 4095);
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
    if (zeroAdjusted < 0) {
      zeroAdjusted = 0;
    }

    filteredPressure[ch] = (currentAlpha * (float)zeroAdjusted) +
                           ((1.0f - currentAlpha) * filteredPressure[ch]);
    int rounded = (int)roundf(filteredPressure[ch]);
    if (rounded < FSR_RUNTIME_DEADZONE) {
      rounded = 0;
    }
    currentPressure[ch] = (uint16_t)constrain(rounded, 0, 4095);
  }
}

/**
 * @brief 플렉스 센서 원시 ADC 및 현재 실제 각도 갱신 (0.1 ADC 절사 평균 사용)
 */
void updateFlexReadings() {
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    uint16_t deciAdc = calibrator[ch].readFlexDeciAdc(32);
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
void updateStateStatusMessage() {
  isWaitingBootConfirm = (systemState != STATE_RUNNING && !isCalibratingNow);
  switch (systemState) {
  case STATE_WAIT_ZERO:
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[1/6] FSR·플렉스 영점 저장 대기 (서보 0°). BOOT 버튼을 누르면 1초 뒤 시작합니다.");
    break;
  case STATE_WAIT_M2_SWEEP:
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[2/6] 2번 모터(3번 마디) 한계 탐색 대기. BOOT 버튼을 누르면 1초 뒤 0.5초/1° 스윕을 시작합니다.");
    break;
  case STATE_WAIT_M1_SWEEP:
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[3/6] 1번 모터(1·2번 마디) 한계 탐색 대기. BOOT 버튼을 누르면 1초 뒤 0.5초/1° 스윕을 시작합니다.");
    break;
  case STATE_WAIT_FSR1:
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[4/6] 1번 FSR 캘리브레이션 대기. BOOT 버튼을 누르면 1초 뒤 측정을 시작합니다.");
    break;
  case STATE_WAIT_FSR2:
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[5/6] 2번 FSR 캘리브레이션 대기. BOOT 버튼을 누르면 1초 뒤 측정을 시작합니다.");
    break;
  case STATE_WAIT_RUN:
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[6/6] 모든 캘리브레이션 완료! BOOT 버튼을 누르면 저장된 1:1:1 LUT로 실행을 시작합니다.");
    break;
  case STATE_RUNNING:
    calibStatusMsg[0] = '\0';
    break;
  }
}

/**
 * @brief 일시정지/잠금 상태 전환 (STATE_RUNNING 전용)
 */
void togglePauseState() {
  isPaused = !isPaused;
  if (isPaused) {
    setAllServosZero();
    delay(150);
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].detach();
    }
    digitalWrite(STATUS_LED_PIN, LOW);
    sendSysLog("warn", "[LOCK] 일시정지/잠금 모드 활성화 (서보 0° 복귀 및 토크 해제)");
  } else {
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
      fingerServo[i].write(0);
      servoTargetAngle[i] = 0;
    }
    digitalWrite(STATUS_LED_PIN, HIGH);
    sendSysLog("info", "[UNLOCK] 일시정지 해제 -> 정상 구동 재개");
  }
}

/**
 * @brief 물리 BOOT 버튼(GPIO 0) 눌림 감지 (디바운스 + 릴리즈 대기)
 */
bool consumeBootButtonPress() {
  bool reading = digitalRead(BOOT_BTN_PIN);
  unsigned long now = millis();
  if (reading == LOW && lastBtnState == HIGH &&
      (now - lastBtnPressTime > BTN_DEBOUNCE_MS)) {
    delay(30);
    if (digitalRead(BOOT_BTN_PIN) == LOW) {
      while (digitalRead(BOOT_BTN_PIN) == LOW) {
        serviceTransports();
        delay(10);
      }
      lastBtnPressTime = millis();
      lastBtnState = HIGH;
      return true;
    }
  }
  lastBtnState = reading;
  return false;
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
    sendSysLog("warn", "[CALIB] BOOT 버튼 입력 감지 -> 현재 캘리브레이션 단계를 중단합니다.");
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

/**
 * @brief BOOT 버튼 누른 후 1초 대기
 */
bool waitOneSecondBeforeCalib(const char *stageLabel) {
  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "%s: 1초 뒤 시작합니다...", stageLabel);
  sendSysLog("calib", "[WAIT 1s] %s - 1초 뒤 시작합니다...", stageLabel);
  broadcastTelemetry();
  if (LutCalibrator::waitWithAbortCheck(CALIB_BOOT_DELAY_MS, calibStepCallback)) {
    return false;
  }
  return true;
}

/**
 * @brief (c) FSR 및 플렉스 센서 영점 저장 실행
 */
__attribute__((noinline)) bool runZeroCalibration() {
  isCalibratingNow = true;
  isWaitingBootConfirm = false;
  calibAbortRequested = false;
  setAllServosZero();

  if (!waitOneSecondBeforeCalib("FSR·플렉스 영점 저장")) {
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[중단됨] 영점 저장이 중단되었습니다. BOOT 버튼을 누르면 1초 뒤 다시 측정합니다.");
    isCalibratingNow = false;
    return false;
  }

  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "FSR(기하평균) 및 플렉스 영점 측정 중...");
  sendSysLog("calib", "[ZERO] 서보 0° 기준 FSR(기하평균) 및 플렉스 센서 영점 측정 시작...");
  broadcastTelemetry();

  double fsrLogSum[NUM_MOTORS] = {0.0};
  uint32_t flexSum[NUM_MOTORS] = {0};

  for (int i = 0; i < ZERO_SAMPLE_COUNT; i++) {
    for (int ch = 0; ch < NUM_MOTORS; ch++) {
      fsrLogSum[ch] += log1p((double)readFsrAdcGeometric(ch));
      flexSum[ch] += (uint32_t)calibrator[ch].readFlexAdc();
    }
    if (LutCalibrator::waitWithAbortCheck(10, calibStepCallback)) {
      snprintf(calibStatusMsg, sizeof(calibStatusMsg),
               "[중단됨] 영점 저장이 중단되었습니다. BOOT 버튼을 누르면 1초 뒤 다시 측정합니다.");
      isCalibratingNow = false;
      return false;
    }
  }

  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    fsrZeroOffset[ch] = (uint16_t)constrain((int)round(expm1(fsrLogSum[ch] / (double)ZERO_SAMPLE_COUNT)), 0, 4095);
    uint16_t flexZero = (uint16_t)(flexSum[ch] / ZERO_SAMPLE_COUNT);
    rawFsrAdc[ch] = fsrZeroOffset[ch];
    rawFlexAdc[ch] = flexZero;
    filteredPressure[ch] = 0.0f;
    currentPressure[ch] = 0;
    calibrator[ch].setFlexZero(flexZero);
    flexSensorValid[ch] = calibrator[ch].isFlexSensorValid(flexZero);

    char key[16];
    snprintf(key, sizeof(key), "%sfsr_z", NVS_PREFIX[ch]);
    prefs.putUShort(key, fsrZeroOffset[ch]);
    snprintf(key, sizeof(key), "%sfz_adc", NVS_PREFIX[ch]);
    prefs.putUShort(key, flexZero);
    snprintf(key, sizeof(key), "%sfz_ok", NVS_PREFIX[ch]);
    prefs.putBool(key, calibrator[ch].hasFlexZero);

    sendSysLog("calib", "[ZERO #%d] 완료 -> FSR 영점=%u, Flex 영점=%u (%.2fV, %s)",
               ch + 1, fsrZeroOffset[ch], flexZero,
               LutCalibrator::adcToVoltage(flexZero),
               flexSensorValid[ch] ? "정상" : "범위밖");
  }

  isCalibratingNow = false;
  return true;
}

/**
 * @brief 모터 스윕 진행률 콜백 (매 1도마다 서보 각도 및 ΔADC 안내 갱신)
 */
void onMotorSweepProgress(uint8_t angle, bool isUp, uint8_t maxAng, int16_t deltaDeciAdc) {
  if (activeSweepMotorIdx >= 0 && activeSweepMotorIdx < NUM_MOTORS) {
    servoTargetAngle[activeSweepMotorIdx] = angle;
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "%d번 모터 %s 스윕: %u°/%u° (Δ%+.1f ADC, 0.5초/1°)",
             activeSweepMotorIdx + 1,
             isUp ? "상승(0→180)" : "하강(최대→0)",
             angle, maxAng, (float)deltaDeciAdc / 10.0f);
  }
}

/**
 * @brief (e, g) 단일 모터 0° -> 180°(한계각) -> 0° 0.5초/1° 양방향 스윕 및 NVS 즉시 저장
 */
__attribute__((noinline)) bool runMotorSweep(int ch) {
  isCalibratingNow = true;
  isWaitingBootConfirm = false;
  calibAbortRequested = false;
  activeSweepMotorIdx = ch;
  setAllServosZero();

  char stageLabel[48];
  snprintf(stageLabel, sizeof(stageLabel), "%d번 모터 한계 탐색", ch + 1);
  if (!waitOneSecondBeforeCalib(stageLabel)) {
    activeSweepMotorIdx = -1;
    isCalibratingNow = false;
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[중단됨] %d번 모터 한계 탐색이 중단되었습니다. BOOT 버튼을 누르면 다시 시도합니다.", ch + 1);
    return false;
  }

  sendSysLog("calib", "[SWEEP #%d] 0° -> 180°(한계각) -> 0° 양방향 스윕 시작 (0.5초당 1°)...", ch + 1);
  char failReason[128] = "";
  bool ok = calibrator[ch].runBidirectionalFlexSweep(
      fingerServo[ch], calibStepCallback, onMotorSweepProgress, failReason, sizeof(failReason));

  activeSweepMotorIdx = -1;
  servoTargetAngle[ch] = 0;
  fingerServo[ch].write(0);
  isCalibratingNow = false;

  if (!ok) {
    const char *reason = failReason[0] ? failReason : "알 수 없는 오류";
    sendSysLog("warn", "[SWEEP #%d] 실패/중단: %s -> 다시 BOOT 버튼을 눌러 재시도하세요.",
               ch + 1, reason);
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[재측정 필요] %d번 모터: %s (BOOT 버튼을 누르면 다시 시도합니다)", ch + 1, reason);
    return false;
  }

  config.extend_limit_angle[ch] = calibrator[ch].extendLimitAngle;
  config.flex_limit_angle[ch] = calibrator[ch].flexLimitAngle;
  calibrator[ch].saveToNvs(prefs);

  sendSysLog("calib",
             "[SWEEP #%d] 완료 및 NVS 저장! 최대각도=%u° (%u단계, 0°=%.1f -> %u°=%.1f, Δ%.1f ADC, 하강 0°=%.1f)",
             ch + 1,
             calibrator[ch].flexLimitAngle,
             calibrator[ch].lutSteps,
             (float)calibrator[ch].flexProfileUp[0] / 10.0f,
             calibrator[ch].flexLimitAngle,
             (float)calibrator[ch].flexProfileUp[calibrator[ch].flexLimitAngle] / 10.0f,
             fabsf((float)calibrator[ch].flexProfileUp[calibrator[ch].flexLimitAngle] -
                   (float)calibrator[ch].flexProfileUp[0]) / 10.0f,
             (float)calibrator[ch].flexProfileDown[0] / 10.0f);
  return true;
}

/**
 * @brief (i, k) 단일 채널 FSR 캘리브레이션 (t=0 ~ t=t_0 측정 -> 1:1:1 LUT 생성 -> NVS 즉시 저장)
 */
__attribute__((noinline)) bool runFsrCalibration(int ch) {
  if (!calibrator[ch].isCalibrated) {
    sendSysLog("warn", "[CALIB FSR #%d] 먼저 %d번 모터 한계 탐색을 완료해야 합니다.", ch + 1, ch + 1);
    return false;
  }

  isCalibratingNow = true;
  isWaitingBootConfirm = false;
  calibAbortRequested = false;
  setAllServosZero();

  char stageLabel[48];
  snprintf(stageLabel, sizeof(stageLabel), "%d번 FSR 캘리브레이션", ch + 1);
  if (!waitOneSecondBeforeCalib(stageLabel)) {
    isCalibratingNow = false;
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[중단됨] %d번 FSR 캘리브레이션이 중단되었습니다. BOOT 버튼을 누르면 다시 시도합니다.", ch + 1);
    return false;
  }

  static uint16_t fsrSamples[FSR_CALIB_MAX_SAMPLES];
  static uint32_t fsrTimesMs[FSR_CALIB_MAX_SAMPLES];

  // 0단계: 이미 눌려있다면 완전히 뗄 때까지 대기
  int releaseConfirm = 0;
  bool wasPrePressed = false;
  while (true) {
    uint16_t rawVal = readFsrAdcGeometric(ch);
    rawFsrAdc[ch] = rawVal;
    int zeroAdj = (int)rawVal - (int)fsrZeroOffset[ch];
    if (zeroAdj < 0) zeroAdj = 0;
    currentPressure[ch] = (uint16_t)zeroAdj;

    if (zeroAdj < FSR_START_THRESH) {
      releaseConfirm++;
      if (!wasPrePressed || releaseConfirm >= 10) {
        break;
      }
    } else {
      if (!wasPrePressed) {
        wasPrePressed = true;
        snprintf(calibStatusMsg, sizeof(calibStatusMsg),
                 "%d번 FSR: 먼저 센서에서 발/손을 완전히 떼주세요...", ch + 1);
        sendSysLog("warn", "[CALIB FSR #%d] 이미 압력이 감지됩니다. 먼저 센서에서 완전히 떼주세요!", ch + 1);
        broadcastTelemetry();
      }
      releaseConfirm = 0;
    }

    if (LutCalibrator::waitWithAbortCheck(FSR_CALIB_INTERVAL_MS, calibStepCallback)) {
      isCalibratingNow = false;
      snprintf(calibStatusMsg, sizeof(calibStatusMsg),
               "[중단됨] %d번 FSR 측정이 중단되었습니다. BOOT 버튼을 누르면 다시 시도합니다.", ch + 1);
      return false;
    }
  }

  // 1단계: FSR 값이 증가하기 시작하는 순간(t=0) 대기
  snprintf(calibStatusMsg, sizeof(calibStatusMsg),
           "%d번 FSR: 천천히 최대 힘까지 일정하게 밟아주세요 (증가 감지 대기중...)", ch + 1);
  sendSysLog("calib", "[CALIB FSR #%d] 증가 시작 감지 대기 중... 0에서 최대 힘까지 일정하게 밟아주세요!", ch + 1);
  broadcastTelemetry();

  int riseConfirm = 0;
  uint16_t firstSample = 0;
  while (true) {
    uint16_t rawVal = readFsrAdcGeometric(ch);
    rawFsrAdc[ch] = rawVal;
    int zeroAdj = (int)rawVal - (int)fsrZeroOffset[ch];
    if (zeroAdj < 0) zeroAdj = 0;
    currentPressure[ch] = (uint16_t)zeroAdj;

    if (zeroAdj >= FSR_START_THRESH) {
      riseConfirm++;
      firstSample = (uint16_t)zeroAdj;
      if (riseConfirm >= 2) {
        break;
      }
    } else {
      riseConfirm = 0;
    }

    if (LutCalibrator::waitWithAbortCheck(FSR_CALIB_INTERVAL_MS, calibStepCallback)) {
      isCalibratingNow = false;
      snprintf(calibStatusMsg, sizeof(calibStatusMsg),
               "[중단됨] %d번 FSR 측정이 중단되었습니다. BOOT 버튼을 누르면 다시 시도합니다.", ch + 1);
      return false;
    }
  }

  // 2단계: t=0 부터 최대치(t=t_0)까지 시간에 따른 기하평균 FSR 기록
  unsigned long startMs = millis() - FSR_CALIB_INTERVAL_MS;
  int count = 0;
  fsrSamples[count] = 0;
  fsrTimesMs[count] = 0;
  count++;
  fsrSamples[count] = firstSample;
  fsrTimesMs[count] = FSR_CALIB_INTERVAL_MS;
  count++;

  uint16_t peakVal = firstSample;
  int peakIdx = 1;
  unsigned long peakElapsedMs = FSR_CALIB_INTERVAL_MS;
  int releaseCount = 0;

  snprintf(calibStatusMsg, sizeof(calibStatusMsg),
           "%d번 FSR 기록 중 (t=0 시작됨)! 최대치까지 밟은 뒤 힘을 빼주세요.", ch + 1);
  sendSysLog("calib", "[CALIB FSR #%d] t=0 시작! 최대 힘까지 일정하게 밟은 뒤 발을 떼면 자동 완료됩니다.", ch + 1);
  broadcastTelemetry();

  while (count < FSR_CALIB_MAX_SAMPLES) {
    if (LutCalibrator::waitWithAbortCheck(FSR_CALIB_INTERVAL_MS, calibStepCallback)) {
      isCalibratingNow = false;
      snprintf(calibStatusMsg, sizeof(calibStatusMsg),
               "[중단됨] %d번 FSR 측정이 중단되었습니다. BOOT 버튼을 누르면 다시 시도합니다.", ch + 1);
      return false;
    }

    uint16_t rawVal = readFsrAdcGeometric(ch);
    rawFsrAdc[ch] = rawVal;
    int zeroAdj = (int)rawVal - (int)fsrZeroOffset[ch];
    if (zeroAdj < 0) zeroAdj = 0;
    uint16_t curVal = (uint16_t)zeroAdj;
    currentPressure[ch] = curVal;

    unsigned long elapsed = millis() - startMs;
    fsrSamples[count] = curVal;
    fsrTimesMs[count] = (uint32_t)elapsed;

    if (curVal > peakVal) {
      peakVal = curVal;
      peakIdx = count;
      peakElapsedMs = elapsed;
      releaseCount = 0;
    } else if (peakVal >= MIN_VALID_PRESSURE_MAX) {
      if ((float)curVal < (float)peakVal * 0.65f) {
        releaseCount++;
        if (releaseCount >= 25) { // 250ms 이상 최대치의 65% 미만으로 감소 -> 최대치 통과 확정
          count++;
          break;
        }
      } else {
        releaseCount = 0;
      }
      if (elapsed - peakElapsedMs >= 2000) { // 최대치 도달 후 2초간 갱신 없음 -> 완료
        count++;
        break;
      }
    }
    count++;
  }

  // 3단계: 0 ~ peakIdx 구간으로 1:1:1 LUT 추출, 과도감소 검사 및 스파이크 평균 대체
  char errMsg[160] = "";
  bool ok = calibrator[ch].buildFsrLutFromTimeSeries(
      fsrSamples, fsrTimesMs, peakIdx + 1, errMsg, sizeof(errMsg));

  currentPressure[ch] = 0;
  filteredPressure[ch] = 0.0f;
  isCalibratingNow = false;

  if (!ok) {
    sendSysLog("warn", "[CALIB FSR #%d] 재측정 필요: %s", ch + 1, errMsg);
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "[재측정 필요] %d번 FSR: %s (BOOT 버튼을 누르면 다시 측정합니다)", ch + 1, errMsg);
    return false;
  }

  config.fsr_max_pressure[ch] = calibrator[ch].pressureMax;
  calibrator[ch].saveToNvs(prefs);

  uint16_t mid = calibrator[ch].lutSteps / 2;
  sendSysLog("calib",
             "[CALIB FSR #%d] 1:1:1 LUT 완성 및 NVS 저장! (t_0=%lums, max=%u | 50%%: 서보%u°/손가락%.1f°/FSR상승%u·하강%u)",
             ch + 1,
             (unsigned long)fsrTimesMs[peakIdx],
             calibrator[ch].pressureMax,
             mid,
             (float)calibrator[ch].actualAngleUp[mid] / 10.0f,
             calibrator[ch].fsrLutUp[mid],
             calibrator[ch].fsrLutDown[mid]);
  return true;
}

/**
 * @brief NVS 설정 및 1:1:1 LUT 로드
 */
bool loadSettings() {
  prefs.begin("sixth_finger", false);
  config.ema_alpha = prefs.getFloat("alpha", 0.25f);
  config.max_step_alpha = prefs.getFloat("max_step", 35.0f);
  config.exp_curve_k = prefs.getFloat("exp_k", 2.5f);
  config.coupling_gamma = prefs.getFloat("gamma", 0.25f);
  config.stall_cutoff_demand = prefs.getUChar("stl_cut", DEFAULT_STALL_CUTOFF);
  config.stall_safe_demand = prefs.getUChar("stl_safe", DEFAULT_STALL_SAFE_HOLD);
  config.stall_protect_ms = prefs.getUInt("stl_ms", DEFAULT_STALL_PROTECT_MS);

  bool allLoaded = true;
  for (int i = 0; i < NUM_MOTORS; i++) {
    char key[16];
    snprintf(key, sizeof(key), "%sfsr_z", NVS_PREFIX[i]);
    fsrZeroOffset[i] = prefs.getUShort(key, 0);

    bool ok = calibrator[i].loadFromNvs(prefs);
    config.extend_limit_angle[i] = calibrator[i].extendLimitAngle;
    config.flex_limit_angle[i] = calibrator[i].flexLimitAngle;
    config.fsr_max_pressure[i] = calibrator[i].pressureMax;
    if (!ok) {
      allLoaded = false;
    }
  }
  return allLoaded;
}

/**
 * @brief 파라미터 및 모든 채널 1:1:1 LUT NVS 영구 저장
 */
void saveSettings() {
  prefs.putFloat("alpha", config.ema_alpha);
  prefs.putFloat("max_step", config.max_step_alpha);
  prefs.putFloat("exp_k", config.exp_curve_k);
  prefs.putFloat("gamma", config.coupling_gamma);
  prefs.putUChar("stl_cut", config.stall_cutoff_demand);
  prefs.putUChar("stl_safe", config.stall_safe_demand);
  prefs.putUInt("stl_ms", config.stall_protect_ms);

  for (int i = 0; i < NUM_MOTORS; i++) {
    char key[16];
    snprintf(key, sizeof(key), "%sfsr_z", NVS_PREFIX[i]);
    prefs.putUShort(key, fsrZeroOffset[i]);
    calibrator[i].saveToNvs(prefs);
  }
  sendSysLog("info", "[NVS] 모든 제어 파라미터 및 1:1:1 양방향 LUT 영구 저장 완료");
}

/**
 * @brief 웹 클라이언트에 현재 설정 파라미터 전송 (정적 버퍼 사용, loopTask 전용)
 */
__attribute__((noinline)) void broadcastConfig() {
  if (ws.count() == 0 && !usbSerialClientActive) return;

  txJsonDoc.clear();
  txJsonDoc["type"] = "config";
  txJsonDoc["motors"] = NUM_MOTORS;
  txJsonDoc["state"] = (uint8_t)systemState;
  txJsonDoc["nvs_ready"] = allMotorsReady();
  txJsonDoc["sim"] = (bool)webSimEnabled;
  txJsonDoc["ema_alpha"] = config.ema_alpha;
  txJsonDoc["max_step"] = config.max_step_alpha;
  txJsonDoc["exp_k"] = config.exp_curve_k;
  txJsonDoc["gamma"] = config.coupling_gamma;
  txJsonDoc["stall_cut"] = config.stall_cutoff_demand;
  txJsonDoc["stall_safe"] = config.stall_safe_demand;
  txJsonDoc["stall_ms"] = config.stall_protect_ms;

  txJsonDoc["ext1"] = calibrator[MOTOR_OUTER_IDX].extendLimitAngle;
  txJsonDoc["flx1"] = calibrator[MOTOR_OUTER_IDX].flexLimitAngle;
  txJsonDoc["cal1"] = calibrator[MOTOR_OUTER_IDX].isCalibrated;
  txJsonDoc["pcal1"] = calibrator[MOTOR_OUTER_IDX].isPressureCalibrated;
  txJsonDoc["pmax1"] = calibrator[MOTOR_OUTER_IDX].pressureMax;
  txJsonDoc["zero1"] = fsrZeroOffset[MOTOR_OUTER_IDX];
  txJsonDoc["fext1"] = calibrator[MOTOR_OUTER_IDX].flexAdcExtend;
  txJsonDoc["fflx1"] = calibrator[MOTOR_OUTER_IDX].flexAdcFlex;
#if NUM_MOTORS >= 2
  txJsonDoc["ext2"] = calibrator[MOTOR_BASE_IDX].extendLimitAngle;
  txJsonDoc["flx2"] = calibrator[MOTOR_BASE_IDX].flexLimitAngle;
  txJsonDoc["cal2"] = calibrator[MOTOR_BASE_IDX].isCalibrated;
  txJsonDoc["pcal2"] = calibrator[MOTOR_BASE_IDX].isPressureCalibrated;
  txJsonDoc["pmax2"] = calibrator[MOTOR_BASE_IDX].pressureMax;
  txJsonDoc["zero2"] = fsrZeroOffset[MOTOR_BASE_IDX];
  txJsonDoc["fext2"] = calibrator[MOTOR_BASE_IDX].flexAdcExtend;
  txJsonDoc["fflx2"] = calibrator[MOTOR_BASE_IDX].flexAdcFlex;
#endif

  size_t n = serializeJson(txJsonDoc, txJsonBuf, sizeof(txJsonBuf));
  if (ws.count() > 0) ws.textAll(txJsonBuf, n);
  if (usbSerialClientActive) sendUsbJson(txJsonBuf);
}

/**
 * @brief 실시간 텔레메트리 웹 브로드캐스트 (정적 버퍼 사용, loopTask 전용)
 */
__attribute__((noinline)) void broadcastTelemetry() {
  if (ws.count() == 0 && !usbSerialClientActive) return;

  txJsonDoc.clear();
  txJsonDoc["type"] = "telemetry";
  txJsonDoc["motors"] = NUM_MOTORS;
  txJsonDoc["state"] = (uint8_t)systemState;
  txJsonDoc["nvs_ready"] = allMotorsReady();
  txJsonDoc["sim"] = (bool)webSimEnabled;

  bool useSimVal = webSimEnabled && (systemState == STATE_RUNNING);
  txJsonDoc["p"] = useSimVal ? webSimPressure[MOTOR_OUTER_IDX] : currentPressure[MOTOR_OUTER_IDX];
  txJsonDoc["fsr_raw"] = rawFsrAdc[MOTOR_OUTER_IDX];
  txJsonDoc["flex_adc"] = rawFlexAdc[MOTOR_OUTER_IDX];
  txJsonDoc["flex_ok"] = flexSensorValid[MOTOR_OUTER_IDX];
  txJsonDoc["fext"] = calibrator[MOTOR_OUTER_IDX].flexAdcExtend;
  txJsonDoc["fflx"] = calibrator[MOTOR_OUTER_IDX].flexAdcFlex;
  txJsonDoc["pmax1"] = calibrator[MOTOR_OUTER_IDX].pressureMax;
  txJsonDoc["pcal1"] = calibrator[MOTOR_OUTER_IDX].isPressureCalibrated;
  txJsonDoc["zero1"] = fsrZeroOffset[MOTOR_OUTER_IDX];
  txJsonDoc["des"] = desiredAngle[MOTOR_OUTER_IDX];
  txJsonDoc["d_srv"] = desiredServoAngle[MOTOR_OUTER_IDX];
  txJsonDoc["a"] = currentAngle[MOTOR_OUTER_IDX];
  txJsonDoc["dem"] = angleDemand[MOTOR_OUTER_IDX];
  txJsonDoc["step"] = appliedAlpha[MOTOR_OUTER_IDX];
  txJsonDoc["target"] = servoTargetAngle[MOTOR_OUTER_IDX];
  txJsonDoc["ext"] = calibrator[MOTOR_OUTER_IDX].extendLimitAngle;
  txJsonDoc["flx"] = calibrator[MOTOR_OUTER_IDX].flexLimitAngle;
  txJsonDoc["cal"] = calibrator[MOTOR_OUTER_IDX].isCalibrated;
  txJsonDoc["stall"] = isStallProtected[MOTOR_OUTER_IDX];
  txJsonDoc["dir1"] = isFlexingDir[MOTOR_OUTER_IDX] ? 1 : -1;

#if NUM_MOTORS >= 2
  txJsonDoc["p2"] = useSimVal ? webSimPressure[MOTOR_BASE_IDX] : currentPressure[MOTOR_BASE_IDX];
  txJsonDoc["fsr_raw2"] = rawFsrAdc[MOTOR_BASE_IDX];
  txJsonDoc["flex_adc2"] = rawFlexAdc[MOTOR_BASE_IDX];
  txJsonDoc["flex_ok2"] = flexSensorValid[MOTOR_BASE_IDX];
  txJsonDoc["fext2"] = calibrator[MOTOR_BASE_IDX].flexAdcExtend;
  txJsonDoc["fflx2"] = calibrator[MOTOR_BASE_IDX].flexAdcFlex;
  txJsonDoc["pmax2"] = calibrator[MOTOR_BASE_IDX].pressureMax;
  txJsonDoc["pcal2"] = calibrator[MOTOR_BASE_IDX].isPressureCalibrated;
  txJsonDoc["zero2"] = fsrZeroOffset[MOTOR_BASE_IDX];
  txJsonDoc["des2"] = desiredAngle[MOTOR_BASE_IDX];
  txJsonDoc["d_srv2"] = desiredServoAngle[MOTOR_BASE_IDX];
  txJsonDoc["a2"] = currentAngle[MOTOR_BASE_IDX];
  txJsonDoc["dem2"] = angleDemand[MOTOR_BASE_IDX];
  txJsonDoc["step2"] = appliedAlpha[MOTOR_BASE_IDX];
  txJsonDoc["pure2"] = rawPureAlpha[MOTOR_BASE_IDX];
  txJsonDoc["target2"] = servoTargetAngle[MOTOR_BASE_IDX];
  txJsonDoc["ext2"] = calibrator[MOTOR_BASE_IDX].extendLimitAngle;
  txJsonDoc["flx2"] = calibrator[MOTOR_BASE_IDX].flexLimitAngle;
  txJsonDoc["cal2"] = calibrator[MOTOR_BASE_IDX].isCalibrated;
  txJsonDoc["stall2"] = isStallProtected[MOTOR_BASE_IDX];
  txJsonDoc["dir2"] = isFlexingDir[MOTOR_BASE_IDX] ? 1 : -1;
#endif

  txJsonDoc["paused"] = isPaused;
  txJsonDoc["calibrating"] = isCalibratingNow;
  txJsonDoc["calib_wait"] = isWaitingBootConfirm;
  txJsonDoc["calib_msg"] = calibStatusMsg;

  size_t n = serializeJson(txJsonDoc, txJsonBuf, sizeof(txJsonBuf));
  if (ws.count() > 0) ws.textAll(txJsonBuf, n);
  if (usbSerialClientActive) sendUsbJson(txJsonBuf);
}

/**
 * @brief 웹소켓 및 USB 시리얼 공통 JSON 명령 처리기
 */
void executeCommandDoc(JsonDocument &doc, bool fromUsb = false) {
  if (fromUsb) {
    usbSerialClientActive = true;
    lastUsbClientSeenMs = millis();
  }

  const char *cmd = doc["cmd"];
  if (!cmd) return;

  if (strcmp(cmd, "ping") == 0) {
    return;
  } else if (strcmp(cmd, "disconnect_usb") == 0) {
    usbSerialClientActive = false;
    if (webSimEnabled && ws.count() == 0) {
      resetWebSimState();
    }
    return;
  } else if (strcmp(cmd, "get_config") == 0) {
    configSyncRequested = true;
    return;
  } else if (strcmp(cmd, "confirm_boot") == 0) {
    if (!isCalibratingNow && systemState != STATE_RUNNING) {
      webBootConfirmRequested = true;
    }
    return;
  } else if (strcmp(cmd, "cancel_calib") == 0) {
    if (isCalibratingNow) {
      calibAbortRequested = true;
    }
    return;
  } else if (strcmp(cmd, "toggle_pause") == 0) {
    if (isCalibratingNow) {
      calibAbortRequested = true;
    } else if (systemState == STATE_RUNNING) {
      pauseToggleRequested = true;
    }
    return;
  } else if (strcmp(cmd, "start_calib") == 0 || strcmp(cmd, "restart_calib") == 0) {
    if (isCalibratingNow) {
      sendSysLog("warn", "[CALIB] 현재 보정이 진행 중입니다. 먼저 중단하세요.");
    } else {
      restartCalibRequested = true;
    }
    return;
  } else if (strcmp(cmd, "use_saved_nvs") == 0) {
    if (isCalibratingNow) {
      sendSysLog("warn", "[CALIB] 현재 보정이 진행 중입니다.");
    } else {
      useSavedNvsRequested = true;
    }
    return;
  } else if (strcmp(cmd, "goto_stage") == 0) {
    if (isCalibratingNow) {
      sendSysLog("warn", "[CALIB] 현재 보정이 진행 중입니다.");
    } else {
      int st = doc["stage"] | -1;
      if (st >= 0 && st <= 5) {
        gotoStageRequested = st;
      }
    }
    return;
  } else if (strcmp(cmd, "save_nvs") == 0) {
    saveNvsRequested = true;
    return;
  } else if (strcmp(cmd, "set_alpha") == 0) {
    config.ema_alpha = constrain(doc["val"].as<float>(), 0.05f, 0.95f);
    sendSysLog("info", "[PARAM] EMA 필터 계수 = %.2f 적용", config.ema_alpha);
  } else if (strcmp(cmd, "set_max_step") == 0) {
    config.max_step_alpha = constrain(doc["val"].as<float>(), 1.0f, 90.0f);
    sendSysLog("info", "[PARAM] 지수함수 최대 변화량 = %.1f° 적용", config.max_step_alpha);
  } else if (strcmp(cmd, "set_exp_k") == 0) {
    config.exp_curve_k = constrain(doc["val"].as<float>(), 0.1f, 8.0f);
    sendSysLog("info", "[PARAM] 지수함수 곡률 k = %.2f 적용", config.exp_curve_k);
  } else if (strcmp(cmd, "set_gamma") == 0) {
    config.coupling_gamma = constrain(doc["val"].as<float>(), 0.0f, 1.0f);
    sendSysLog("info", "[PARAM] 3번 마디 전향 보상 계수 γ = %.2f 적용", config.coupling_gamma);
  } else if (strcmp(cmd, "set_stall_params") == 0) {
    if (doc.containsKey("safe")) {
      config.stall_safe_demand = (uint8_t)constrain(doc["safe"].as<int>(), 30, 175);
    }
    if (doc.containsKey("cutoff")) {
      config.stall_cutoff_demand = (uint8_t)constrain(doc["cutoff"].as<int>(), (int)config.stall_safe_demand, 180);
    }
    if (doc.containsKey("ms")) {
      config.stall_protect_ms = (uint32_t)constrain(doc["ms"].as<long>(), 500L, 30000L);
    }
    sendSysLog("info", "[PARAM] 과부하 제한: 감지>%u°, 제한=%u°, 시간=%lums",
               config.stall_cutoff_demand, config.stall_safe_demand, (unsigned long)config.stall_protect_ms);
  } else if (strcmp(cmd, "set_sim") == 0) {
    bool en = doc["enable"] | false;
    if (en) {
      if (systemState != STATE_RUNNING) {
        sendSysLog("warn", "[SIM] 캘리브레이션 완료 및 실행 모드 진입 후 가상 압력을 사용할 수 있습니다.");
        webSimEnabled = false;
        broadcastConfig();
        return;
      }
      webSimPressure[MOTOR_OUTER_IDX] = (uint16_t)constrain(doc["p1"] | 0, 0, 4095);
      webSimBlock[MOTOR_OUTER_IDX] = (bool)(doc["b1"] | false);
#if NUM_MOTORS >= 2
      webSimPressure[MOTOR_BASE_IDX] = (uint16_t)constrain(doc["p2"] | 0, 0, 4095);
      webSimBlock[MOTOR_BASE_IDX] = (bool)(doc["b2"] | false);
#endif
      webSimEnabled = true;
    } else {
      webSimEnabled = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        webSimPressure[i] = 0;
        webSimBlock[i] = false;
      }
    }
  }
}

/**
 * @brief USB 시리얼 JSON 명령 논블로킹 수신 (정적 JsonDocument 사용)
 */
void pollUsbSerialCommands() {
  static StaticJsonDocument<512> rxDoc;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialRxOverflow) {
        serialRxOverflow = false;
        serialRxLen = 0;
        continue;
      }
      if (serialRxLen > 0) {
        serialRxBuf[serialRxLen] = '\0';
        char *start = serialRxBuf;
        while (*start == ' ' || *start == '\t') start++;
        size_t len = strlen(start);
        while (len > 0 && (start[len - 1] == ' ' || start[len - 1] == '\t')) start[--len] = '\0';
        if (len > 0) {
          rxDoc.clear();
          if (start[0] == '{') {
            if (!deserializeJson(rxDoc, start, len)) {
              executeCommandDoc(rxDoc, true);
            }
          } else {
            rxDoc["cmd"] = start;
            executeCommandDoc(rxDoc, true);
          }
        }
        serialRxLen = 0;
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

void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT &&
      len > 0 && len < sizeof(pendingWsCmdRing[0])) {
    portENTER_CRITICAL(&wsCmdMux);
    uint8_t nextHead = (uint8_t)((wsCmdHead + 1) % WS_CMD_RING_SIZE);
    if (nextHead == wsCmdTail) {
      // 링 버퍼가 가득 차면 가장 오래된 항목을 한 칸 밀어 새 명령을 보존
      wsCmdTail = (uint8_t)((wsCmdTail + 1) % WS_CMD_RING_SIZE);
    }
    memcpy(pendingWsCmdRing[wsCmdHead], data, len);
    pendingWsCmdRing[wsCmdHead][len] = '\0';
    wsCmdHead = nextHead;
    portEXIT_CRITICAL(&wsCmdMux);
  }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    wsConnectedClientId = client->id();
    wsConnectLogPending = true;
    configSyncRequested = true;
  } else if (type == WS_EVT_DISCONNECT) {
    if (webSimEnabled && ws.count() == 0 && !usbSerialClientActive) {
      resetWebSimState();
    }
  } else if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

/**
 * @brief WebSocket 및 USB 시리얼 수신/동기화 처리를 loopTask에서 안전하게 실행
 */
void serviceTransports() {
  static StaticJsonDocument<512> wsDoc;
  static char wsCmdCopy[256];

  if (ws.count() > 0) {
    ws.cleanupClients();
  }

  while (true) {
    size_t copyLen = 0;
    portENTER_CRITICAL(&wsCmdMux);
    if (wsCmdTail != wsCmdHead) {
      copyLen = strlen(pendingWsCmdRing[wsCmdTail]);
      if (copyLen >= sizeof(wsCmdCopy)) copyLen = sizeof(wsCmdCopy) - 1;
      memcpy(wsCmdCopy, pendingWsCmdRing[wsCmdTail], copyLen);
      wsCmdCopy[copyLen] = '\0';
      wsCmdTail = (uint8_t)((wsCmdTail + 1) % WS_CMD_RING_SIZE);
    }
    portEXIT_CRITICAL(&wsCmdMux);

    if (copyLen == 0) break;

    wsDoc.clear();
    if (!deserializeJson(wsDoc, wsCmdCopy, copyLen)) {
      executeCommandDoc(wsDoc, false);
    }
  }

  pollUsbSerialCommands();

  if (wsConnectLogPending) {
    wsConnectLogPending = false;
    sendSysLog("info", "[WS] 웹 대시보드 연결됨 (ID: %lu)", (unsigned long)wsConnectedClientId);
  }

  if (configSyncRequested) {
    configSyncRequested = false;
    broadcastConfig();
    broadcastTelemetry();
  }
}

void setup() {
  Serial.setRxBufferSize(512);
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(150);
  Serial.println("\n==========================================");
  Serial.printf("  여섯 번째 손가락 통합 제어기 (%d모터, 1:1:1 양방향 LUT)\n", NUM_MOTORS);
  Serial.println("==========================================");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);

  // (a) 서보모터 초기화 및 즉시 0도 지정
  for (int i = 0; i < NUM_MOTORS; i++) {
    pinMode(FLEX_PINS[i], INPUT);
    pinMode(FSR_PINS[i], INPUT);
    calibrator[i].configure(FLEX_PINS[i], NVS_PREFIX[i], i + 1);

    ESP32PWM::allocateTimer(i);
    fingerServo[i].setPeriodHertz(50);
    fingerServo[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
  }
  setAllServosZero();

  // NVS 로드 (아크코사인 기본값 없음)
  bool hasSaved = loadSettings();

  LittleFS.begin(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP("Sixth-Finger-AP", "", WIFI_AP_CHANNEL);

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();

  // (b) 작동 직후 영점 저장 대기 상태로 진입 (자동 캘리 실행 안 함)
  systemState = STATE_WAIT_ZERO;
  updateStateStatusMessage();

  Serial.println("[INIT] 모든 서보를 0°로 설정했습니다.");
  if (hasSaved) {
    Serial.println("[INIT] NVS에 저장된 1:1:1 LUT가 있습니다. 새로 캘리하려면 BOOT를, 기존 LUT로 바로 실행하려면 웹에서 [저장된 LUT로 실행]을 누르세요.");
  } else {
    Serial.println("[INIT] 저장된 1:1:1 LUT가 없습니다. BOOT 버튼을 눌러 영점 저장부터 순차 캘리브레이션을 진행하세요.");
  }
  lastControlTime = millis();
}

/**
 * @brief 현재 대기 상태(STATE_WAIT_*)에서 BOOT(또는 웹 확인) 입력 시 다음 단계 수행
 */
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
      sendSysLog("info", "[RUN] 저장된 1:1:1 양방향 LUT로 정상 구동을 시작합니다!");
    } else {
      sendSysLog("warn", "[RUN] 캘리브레이션이 완료되지 않은 채널이 있어 실행할 수 없습니다.");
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

void loop() {
  unsigned long now = millis();
  serviceTransports();

  if (usbSerialClientActive && (now - lastUsbClientSeenMs > USB_CLIENT_TIMEOUT_MS)) {
    usbSerialClientActive = false;
  }
  if (webSimEnabled && ws.count() == 0 && !usbSerialClientActive) {
    resetWebSimState();
  }

  // 비동기 웹 명령 처리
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
    sendSysLog("calib", "[CALIB] 처음(영점 저장 대기)부터 캘리브레이션을 다시 시작합니다.");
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
      sendSysLog("info", "[NVS] 저장된 1:1:1 LUT 로드 확인 -> 실행 대기 상태로 이동했습니다. BOOT 버튼을 누르면 실행됩니다.");
    } else {
      sendSysLog("warn", "[NVS] NVS에 완료된 1:1:1 LUT가 없습니다. 캘리브레이션을 먼저 진행하세요.");
    }
    broadcastConfig();
    broadcastTelemetry();
  }

  if (gotoStageRequested >= 0) {
    int st = gotoStageRequested;
    gotoStageRequested = -1;
    resetWebSimState();
    if (isPaused) togglePauseState();
    setAllServosZero();
    if (st == 5 && !allMotorsReady()) {
      sendSysLog("warn", "[STAGE] 모든 모터와 FSR 캘리브레이션이 완료되어야 실행 대기로 이동할 수 있습니다.");
    } else {
      systemState = (SystemState)st;
      updateStateStatusMessage();
      sendSysLog("calib", "[STAGE] 단계 이동: %s", calibStatusMsg);
    }
    broadcastConfig();
    broadcastTelemetry();
  }

  // 상태별 BOOT 버튼 처리
  if (systemState != STATE_RUNNING) {
    if (consumeBootButtonPress() || webBootConfirmRequested) {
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

  // 20ms(50Hz) 제어 및 센서 갱신 루프
  if (now - lastControlTime >= CONTROL_INTERVAL_MS) {
    lastControlTime = now;

    // 1. 기하평균 FSR 및 플렉스 센서 상시 샘플링
    updateLocalFsrPressure();
    updateFlexReadings();

    // 대기 상태에서는 서보를 항상 0°로 유지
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
      // 안전 가드: 미보정 상태에서는 절대 구동하지 않음
      setAllServosZero();
      systemState = STATE_WAIT_ZERO;
      updateStateStatusMessage();
      broadcastConfig();
    } else if (!isPaused) {
      // 2. 1:1:1 양방향 LUT 기반 목표 서보 각도 산출
      for (int i = 0; i < NUM_MOTORS; i++) {
        uint16_t activePressure = webSimEnabled ? webSimPressure[i] : currentPressure[i];

        // 와이어 유격 보완 피크/밸리 추적 히스테리시스 및 방향 전환 시 튐(Jerk) 방지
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

        int16_t span = (int16_t)calibrator[i].flexLimitAngle;
        if (span < 10) span = 10;
        int16_t effectiveDemand = (int16_t)constrain(
            (int)roundf((float)servoErr * 180.0f / (float)span), -180, 180);

        // 과부하(Stall) 검사: 실제 손가락 각도 추종 오차 기반 (소변위 채널 오작동 방지)
        int16_t fingerErr = (int16_t)desiredAngle[i] - (int16_t)currentAngle[i];
        int16_t effFingerErr = (int16_t)constrain(
            (int)roundf((float)fingerErr * 180.0f / (float)span), -180, 180);

        if (flexSensorValid[i] && calibrator[i].hasReliableStallFeedback() &&
            abs(effFingerErr) > (int16_t)config.stall_cutoff_demand) {
          if (highDemandStartTime[i] == 0) {
            highDemandStartTime[i] = now;
          } else if (now - highDemandStartTime[i] >= config.stall_protect_ms) {
            if (!isStallProtected[i]) {
              isStallProtected[i] = true;
              sendSysLog("warn", "[STALL #%d] 과부하 감지 -> 안전 요구치 ±%u° 제한",
                         i + 1, config.stall_safe_demand);
            }
            int16_t sign = (effectiveDemand >= 0) ? 1 : -1;
            if (abs(effectiveDemand) > (int16_t)config.stall_safe_demand) {
              effectiveDemand = sign * (int16_t)config.stall_safe_demand;
            }
          }
        } else {
          if (isStallProtected[i]) {
            sendSysLog("info", "[STALL #%d] 과부하 보호 해제", i + 1);
          }
          highDemandStartTime[i] = 0;
          isStallProtected[i] = false;
        }

        // 지수함수 변화량 산출 및 오버슈트 방지 클램핑 (발진 원천 차단)
        int16_t step = computeExponentialAlpha(effectiveDemand);
        if (servoErr > 0 && step > servoErr) step = servoErr;
        if (servoErr < 0 && step < servoErr) step = servoErr;
        rawPureAlpha[i] = step;
      }

      // 1번 모터 최종 서보 지령
      int16_t alpha1 = rawPureAlpha[MOTOR_OUTER_IDX];
      appliedAlpha[MOTOR_OUTER_IDX] = alpha1;
      int16_t nextServo1 = (int16_t)servoTargetAngle[MOTOR_OUTER_IDX] + alpha1;
      servoTargetAngle[MOTOR_OUTER_IDX] = (uint8_t)constrain(
          nextServo1, 0, (int16_t)calibrator[MOTOR_OUTER_IDX].flexLimitAngle);

#if NUM_MOTORS >= 2
      // 2번 모터 전향 교차 결합 보상 적용 (무부하 0° 시 역주행/자체 움직임 차단)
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
          nextServo2, 0, (int16_t)calibrator[MOTOR_BASE_IDX].flexLimitAngle);
#endif

      // 서보 PWM 출력
      for (int i = 0; i < NUM_MOTORS; i++) {
        fingerServo[i].write(servoTargetAngle[i]);
      }
    }
  }

  // 실시간 텔레메트리 송신 (100ms 주기)
  static unsigned long lastTelemetryTime = 0;
  if (now - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = now;
    broadcastTelemetry();
  }

  // 일반 시리얼 모니터용 1초 주기 진단 출력 (웹 시리얼 연결 시 JSON 보호 위해 생략)
  static unsigned long lastSerialAdcTime = 0;
  if (!isCalibratingNow && !usbSerialClientActive && (now - lastSerialAdcTime >= 1000)) {
    lastSerialAdcTime = now;
#if NUM_MOTORS >= 2
    Serial.printf("[STATE=%u] FSR1(raw=%u,z=%u,p=%u) FLEX1(%u,%u°->S%u°) | FSR2(raw=%u,z=%u,p=%u) FLEX2(%u,%u°->S%u°)\n",
                  (unsigned)systemState,
                  rawFsrAdc[0], fsrZeroOffset[0], currentPressure[0],
                  rawFlexAdc[0], currentAngle[0], servoTargetAngle[0],
                  rawFsrAdc[1], fsrZeroOffset[1], currentPressure[1],
                  rawFlexAdc[1], currentAngle[1], servoTargetAngle[1]);
#else
    Serial.printf("[STATE=%u] FSR1(raw=%u,z=%u,p=%u) FLEX1(%u,%u°->S%u°)\n",
                  (unsigned)systemState,
                  rawFsrAdc[0], fsrZeroOffset[0], currentPressure[0],
                  rawFlexAdc[0], currentAngle[0], servoTargetAngle[0]);
#endif
  }
}
