/**
 * @file main.cpp
 * @brief 팔 구동부 통합 제어기 (Unified Forearm Actuator & Server) - ESP32 DevKitC V4
 * @details 1. 단일 ESP32 보드에서 서보모터(GPIO 18, 19), 플렉스 센서(GPIO 35, 34),
 *             FSR 압력 센서(GPIO 32, 33)를 모두 직접 유선 처리 (단일/듀얼 모터 호환)
 *          2. 채널별 가변 N단계 LUT(플렉스 선형화 또는 arccos 기본값) + 사용자 실측 압력 상한(pressureMax) 스케일링
 *          3. 가동 범위 정규화 요구치(effectiveDemand) 기반 지수함수적 변화량(alpha) 및 유격 보상(slackOffset)
 *          4. 1번 모터 작동/파지 시 3번 마디 간섭을 방지하는 전향 교차 결합 보상(Feedforward Decoupling)
 *          5. 내장 버튼(GPIO 0) 일시정지/잠금, 중단 가능한 캘리브레이션, 양방향 과부하 보호 및 웹 HIL 시뮬레이터 지원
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

// 핀 정의 (Wi-Fi SoftAP 공존 시 충돌 없는 ADC1 전용 핀만 사용)
#define SERVO_PIN_1 18   // 1번 서보모터 신호 핀 (바깥쪽 1, 2번 마디 구동)
#define SERVO_PIN_2 19   // 2번 서보모터 신호 핀 (손날 쪽 3번 마디 구동)
#define FLEX_PIN_1 35    // 1번 플렉스 센서 핀 (1, 2번 마디 각도 측정, ADC1_CH7, 20kΩ 풀다운)
#define FLEX_PIN_2 34    // 2번 플렉스 센서 핀 (3번 마디 각도 측정, ADC1_CH6, 20kΩ 풀다운)
#define FSR_PIN_1 32     // 1번 FSR 센서 핀 (바깥쪽 1, 2번 마디 제어용, ADC1_CH4, 1kΩ 풀다운)
#define FSR_PIN_2 33     // 2번 FSR 센서 핀 (손날 쪽 3번 마디 제어용, ADC1_CH5, 1kΩ 풀다운)
#define PAUSE_BTN_PIN 0  // 일시정지/잠금 토글용 내장 BOOT 버튼 (GPIO 0, Active LOW)
#define STATUS_LED_PIN 2 // 동작/일시정지 상태 표시용 내장 LED (GPIO 2)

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

// 제어 주기 및 안전 타이머 기본 상수
#define CONTROL_INTERVAL_MS 20        // 서보 제어 루프 주기 (20ms, 50Hz)
#define FSR_ZERO_SAMPLE_COUNT 50      // 무부하 영점 샘플링 횟수 (0.5초)
#define FLEX_ZERO_SAMPLE_COUNT 50     // 플렉스 기본상태 기준점 샘플링 횟수 (0.5초)
#define FSR_ADC_AVG_SAMPLES 8         // Wi-Fi SoftAP 공존 시 ADC 노이즈 억제용 평균 횟수
#define FSR_RAMP_CALIB_MS 5000        // 사용자 5초 연속 램프 압력 곡선 실측 시간 (5초)
#define FSR_RAMP_INTERVAL_MS 10       // 램프 샘플링 주기 (10ms, 100Hz -> 500샘플)
#define FSR_RAMP_MAX_SAMPLES 520      // 5초(500개) + 여유분 버퍼 크기
#define USB_CLIENT_TIMEOUT_MS 6000    // USB 웹 시리얼 연결 유지 타임아웃 (6초)
#define CALIB_COUNTDOWN_SEC 3         // BOOT 버튼 확인 후 각 캘리브레이션 단계 시작 전 카운트다운 (초)
#define DEFAULT_STALL_PROTECT_MS 5000 // 각도 변화 요구치 과부하 지속 허용 기본 시간 (5초)
#define DEFAULT_STALL_CUTOFF 150      // 과부하 감지 커트라인 기본 요구치 (150도 초과)
#define DEFAULT_STALL_SAFE_HOLD 140   // 과부하 시 강제 조정할 안전 유지 기본 요구치 (140도)
#define BTN_DEBOUNCE_MS 250           // 버튼 채터링 방지 디바운스 시간 (250ms)
#define TELEMETRY_INTERVAL_MS 100     // 웹소켓 실시간 데이터 전송 주기
#define SLACK_COMP_ZONE_DEG 20        // 미세 유격 보상 활성화 요구치 구간 (20도 이하)
#define SLACK_COMP_STEP_DEG 0.4f      // 정지 시 주기당 유격 보상 누적량 (도)
#define SLACK_COMP_MAX_DEG 4.0f       // 최대 유격 보상 상한 (±4도)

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
    .flex_limit_angle = {180, 180}
#else
    .fsr_max_pressure = {DEFAULT_PRESSURE_MAX},
    .extend_limit_angle = {0},
    .flex_limit_angle = {180}
#endif
};

// 채널별 핵심 제어 변수 ([0]: 1번 모터/1·2번 마디, [1]: 2번 모터/3번 마디)
volatile uint16_t currentPressure[NUM_MOTORS] = {0};
float filteredPressure[NUM_MOTORS] = {0.0f};
uint16_t fsrZeroOffset[NUM_MOTORS] = {0};
uint16_t rawFsrAdc[NUM_MOTORS] = {0};       // 영점 차감 전 실시간 FSR 원시 ADC (0~4095)
uint16_t rawFlexAdc[NUM_MOTORS] = {0};      // 실시간 플렉스 센서 원시 ADC (0~4095)
bool flexSensorValid[NUM_MOTORS] = {false}; // 플렉스 센서 유효 연결 여부 (50 <= ADC <= 4000)

uint8_t desiredAngle[NUM_MOTORS] = {0};     // 1. 압력 센서에 따른 목표 각도 (LUT 변환값)
uint8_t currentAngle[NUM_MOTORS] = {0};     // 2. 플렉스 센서에 따른 현재 실제 마디 각도
uint8_t servoTargetAngle[NUM_MOTORS] = {0}; // 3. 서보모터의 이번 주기 최종 지령 각도
int16_t angleDemand[NUM_MOTORS] = {0};      // 4. 각도 변화 요구치 (desiredAngle - currentAngle)
int16_t appliedAlpha[NUM_MOTORS] = {0};     // 5. 지수함수 및 전향 보상을 거쳐 도출된 실제 각도 변화 목표량(α)
int16_t rawPureAlpha[NUM_MOTORS] = {0};     // 6. 전향 보상 적용 전 순수 지수함수 변화량

// 일시정지/잠금(Pause & Lock), 비동기 웹 명령 및 안전 타이머 상태 변수
bool isPaused = false;
bool isCalibratingNow = false;
bool isWaitingBootConfirm = false;
char calibStatusMsg[128] = "";
volatile bool calibRequested = false;
volatile bool flexCalibRequested = false;
volatile bool fsrCalibRequested = false;
volatile bool fsrZeroRequested = false;
volatile bool flexZeroRequested = false;
volatile bool pauseToggleRequested = false;
volatile bool resetLutRequested = false;
volatile bool saveNvsRequested = false;
volatile bool webSimEnabled = false;
volatile uint16_t webSimPressure[NUM_MOTORS] = {0};
volatile bool webSimBlock[NUM_MOTORS] = {false};
bool usbSerialClientActive = false;
unsigned long lastUsbClientSeenMs = 0;
char serialRxBuf[384] = "";
size_t serialRxLen = 0;
bool serialRxOverflow = false;
bool lastBtnState = HIGH;
unsigned long lastBtnPressTime = 0;

unsigned long highDemandStartTime[NUM_MOTORS] = {0};
bool isStallProtected[NUM_MOTORS] = {false};
float slackOffset[NUM_MOTORS] = {0.0f};
uint8_t prevMeasuredAngle[NUM_MOTORS] = {0};
int8_t prevDemandSign[NUM_MOTORS] = {0};
unsigned long lastControlTime = 0;

// 전방 선언
void broadcastConfig();
void broadcastTelemetry();
void saveSettings();
void checkPauseButton();
void pollUsbSerialCommands();

/**
 * @brief USB 웹 시리얼 브리지(@JSON: 프레임)로 JSON 문자열 송신
 */
void sendUsbJson(const String &jsonStr) {
  String packet;
  packet.reserve(jsonStr.length() + 8);
  packet = "@JSON:";
  packet += jsonStr;
  packet += '\n';
  Serial.print(packet);
}

/**
 * @brief 시리얼 모니터 및 웹 대시보드 터미널(Wi-Fi/USB)로 시스템 로그 동시 전송
 */
void sendSysLog(const char *level, const char *fmt, ...) {
  char msgBuf[224];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msgBuf, sizeof(msgBuf), fmt, args);
  va_end(args);

  Serial.println(msgBuf);

  if (ws.count() > 0 || usbSerialClientActive) {
    StaticJsonDocument<320> doc;
    doc["type"] = "log";
    doc["level"] = level;
    doc["msg"] = msgBuf;
    String out;
    serializeJson(doc, out);
    if (ws.count() > 0) {
      ws.textAll(out);
    }
    if (usbSerialClientActive) {
      sendUsbJson(out);
    }
  }
}

/**
 * @brief 유선 직결 FSR 센서 ADC 평균 읽기 (Wi-Fi 공존 노이즈 억제)
 */
uint16_t readFsrAdc(int ch) {
  uint32_t sum = 0;
  for (int i = 0; i < FSR_ADC_AVG_SAMPLES; i++) {
    sum += analogRead(FSR_PINS[ch]);
  }
  return (uint16_t)(sum / FSR_ADC_AVG_SAMPLES);
}

/**
 * @brief 유선 직결 FSR 센서 무부하 영점 보정 (모든 활성 채널 동시 샘플링)
 */
void calibrateFsrZeroOffset() {
  uint32_t sum[NUM_MOTORS] = {0};
  for (int i = 0; i < FSR_ZERO_SAMPLE_COUNT; i++) {
    for (int ch = 0; ch < NUM_MOTORS; ch++) {
      sum[ch] += readFsrAdc(ch);
    }
    delay(10);
  }
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    fsrZeroOffset[ch] = (uint16_t)(sum[ch] / FSR_ZERO_SAMPLE_COUNT);
    rawFsrAdc[ch] = fsrZeroOffset[ch];
    filteredPressure[ch] = 0.0f;
    currentPressure[ch] = 0;
    sendSysLog("calib", "[FSR #%d (GPIO %u)] 무부하 영점 보정 완료: Offset = %u",
               ch + 1, FSR_PINS[ch], fsrZeroOffset[ch]);
  }
}

/**
 * @brief 20ms 제어 주기마다 유선 직결 FSR 압력값을 읽고 영점 보정 및 EMA 필터링 수행
 */
void updateLocalFsrPressure() {
  float currentAlpha = config.ema_alpha;
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    uint16_t rawVal = readFsrAdc(ch);
    rawFsrAdc[ch] = rawVal;
    int zeroAdjusted = (int)rawVal - (int)fsrZeroOffset[ch];
    if (zeroAdjusted < 0)
      zeroAdjusted = 0;

    filteredPressure[ch] = (currentAlpha * (float)zeroAdjusted) +
                           ((1.0f - currentAlpha) * filteredPressure[ch]);
    currentPressure[ch] =
        (uint16_t)constrain((int)round(filteredPressure[ch]), 0, 4095);
  }
}

/**
 * @brief 플렉스 센서 원시 ADC 및 유효 범위 상태 갱신
 */
void updateFlexRawReadings() {
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    uint16_t adc = calibrator[ch].readFlexAdc();
    rawFlexAdc[ch] = adc;
    flexSensorValid[ch] = calibrator[ch].isFlexSensorValid(adc);
  }
}

/**
 * @brief 플렉스 센서 기본상태(0° 신전 무부하) 전압/ADC 기준점 측정 및 선택적 NVS 저장
 */
void calibrateFlexZeroOffset(bool saveToFlash = false) {
  uint32_t sum[NUM_MOTORS] = {0};
  for (int i = 0; i < FLEX_ZERO_SAMPLE_COUNT; i++) {
    for (int ch = 0; ch < NUM_MOTORS; ch++) {
      sum[ch] += calibrator[ch].readFlexAdc();
    }
    delay(10);
  }
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    uint16_t avgAdc = (uint16_t)(sum[ch] / FLEX_ZERO_SAMPLE_COUNT);
    rawFlexAdc[ch] = avgAdc;
    bool ok = calibrator[ch].updateFlexBaseline(avgAdc);
    flexSensorValid[ch] = calibrator[ch].isFlexSensorValid(avgAdc);
    if (ok) {
      if (saveToFlash) {
        calibrator[ch].saveToNvs(prefs);
      }
      sendSysLog("calib",
                 "[FLEX #%d (GPIO %u)] 기본상태 기준점 %s 완료: ADC = %u (%.2fV, 굴곡끝=%u)",
                 ch + 1, FLEX_PINS[ch], saveToFlash ? "측정·저장" : "측정",
                 avgAdc, LutCalibrator::adcToVoltage(avgAdc),
                 calibrator[ch].flexAdcFlex);
    } else {
      sendSysLog("warn",
                 "[FLEX #%d (GPIO %u)] 기본상태 측정값(%u)이 유효 범위를 벗어나 기존 기준점(%u, %.2fV)을 유지합니다.",
                 ch + 1, FLEX_PINS[ch], avgAdc, calibrator[ch].flexAdcExtend,
                 LutCalibrator::adcToVoltage(calibrator[ch].flexAdcExtend));
    }
  }
}

/**
 * @brief 웹 클라이언트에 현재 설정된 파라미터 전체 전송
 */
void broadcastConfig() {
  if (ws.count() == 0 && !usbSerialClientActive)
    return;

  StaticJsonDocument<1280> doc;
  doc["type"] = "config";
  doc["motors"] = NUM_MOTORS;
  doc["sim"] = (bool)webSimEnabled;
  doc["ema_alpha"] = config.ema_alpha;
  doc["max_step"] = config.max_step_alpha;
  doc["exp_k"] = config.exp_curve_k;
  doc["gamma"] = config.coupling_gamma;
  doc["stall_cut"] = config.stall_cutoff_demand;
  doc["stall_safe"] = config.stall_safe_demand;
  doc["stall_ms"] = config.stall_protect_ms;
  doc["ext1"] = calibrator[MOTOR_OUTER_IDX].extendLimitAngle;
  doc["flx1"] = calibrator[MOTOR_OUTER_IDX].flexLimitAngle;
  doc["cal1"] = calibrator[MOTOR_OUTER_IDX].isCalibrated;
  doc["pcal1"] = calibrator[MOTOR_OUTER_IDX].isPressureCalibrated;
  doc["pmax1"] = calibrator[MOTOR_OUTER_IDX].pressureMax;
  doc["zero1"] = fsrZeroOffset[MOTOR_OUTER_IDX];
  doc["fext1"] = calibrator[MOTOR_OUTER_IDX].flexAdcExtend;
  doc["fflx1"] = calibrator[MOTOR_OUTER_IDX].flexAdcFlex;
#if NUM_MOTORS >= 2
  doc["ext2"] = calibrator[MOTOR_BASE_IDX].extendLimitAngle;
  doc["flx2"] = calibrator[MOTOR_BASE_IDX].flexLimitAngle;
  doc["cal2"] = calibrator[MOTOR_BASE_IDX].isCalibrated;
  doc["pcal2"] = calibrator[MOTOR_BASE_IDX].isPressureCalibrated;
  doc["pmax2"] = calibrator[MOTOR_BASE_IDX].pressureMax;
  doc["zero2"] = fsrZeroOffset[MOTOR_BASE_IDX];
  doc["fext2"] = calibrator[MOTOR_BASE_IDX].flexAdcExtend;
  doc["fflx2"] = calibrator[MOTOR_BASE_IDX].flexAdcFlex;
#endif

  String out;
  serializeJson(doc, out);
  if (ws.count() > 0) {
    ws.textAll(out);
  }
  if (usbSerialClientActive) {
    sendUsbJson(out);
  }
}

/**
 * @brief 일시정지/잠금(Pause & Lock) 상태 전환 함수 (모든 서보 동시 잠금/해제)
 */
void togglePauseState() {
  isPaused = !isPaused;
  if (isPaused) {
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].write(calibrator[i].extendLimitAngle);
      highDemandStartTime[i] = 0;
      isStallProtected[i] = false;
      appliedAlpha[i] = 0;
      slackOffset[i] = 0.0f;
      prevDemandSign[i] = 0;
    }
    delay(150);
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].detach();
    }
    digitalWrite(STATUS_LED_PIN, LOW);
    sendSysLog(
        "warn",
        "[LOCK] 일시정지/잠금 모드 활성화 (모든 서보 토크 해제 및 입력 차단)");
  } else {
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
    }
    digitalWrite(STATUS_LED_PIN, HIGH);
    sendSysLog("info", "[UNLOCK] 일시정지 해제 -> 정상 구동 모드 재개");
  }
}

/**
 * @brief 내장 버튼(GPIO 0) 입력 확인 및 디바운싱 처리
 */
void checkPauseButton() {
  bool reading = digitalRead(PAUSE_BTN_PIN);
  unsigned long now = millis();

  if (reading == LOW && lastBtnState == HIGH &&
      (now - lastBtnPressTime > BTN_DEBOUNCE_MS)) {
    lastBtnPressTime = now;
    togglePauseState();
  }
  lastBtnState = reading;
}

/**
 * @brief 각도 변화 요구치(demand)에 따른 지수함수적 변화량 alpha 계산
 */
int16_t computeExponentialAlpha(int16_t demand) {
  if (demand == 0)
    return 0;

  int16_t sign = (demand > 0) ? 1 : -1;
  float absDemand = (float)abs(demand);
  if (absDemand > 180.0f)
    absDemand = 180.0f;

  float normalized = absDemand / 180.0f;
  float k = config.exp_curve_k;
  if (k < 0.05f)
    k = 0.05f;
  float expFactor = (expf(k * normalized) - 1.0f) / (expf(k) - 1.0f);

  float rawAlpha = config.max_step_alpha * expFactor;
  int16_t step = (int16_t)round(rawAlpha);

  if (step < 1)
    step = 1;

  return sign * step;
}

/**
 * @brief 캘리브레이션 중 비상 정지 버튼 확인 및 웹 대시보드 실시간 텔레메트리 송신
 */
bool calibStepCallback() {
  if (ws.count() > 0) {
    ws.cleanupClients();
  }
  pollUsbSerialCommands();
  checkPauseButton();

  if (pauseToggleRequested) {
    pauseToggleRequested = false;
    togglePauseState();
  }

  if (isPaused) {
    return true;
  }

  static unsigned long lastCalibTelemetryTime = 0;
  unsigned long now = millis();
  if (now - lastCalibTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastCalibTelemetryTime = now;
    updateFlexRawReadings();
    broadcastTelemetry();
  }
  return false;
}

/**
 * @brief BOOT 버튼 확인 직후 시리얼·웹 터미널 및 배너로 3초 카운트다운 수행
 * @return true: 카운트다운 완료, false: 취소/비상정지 요청으로 중단됨
 */
bool runCalibCountdown(const char *stageLabel, int seconds = CALIB_COUNTDOWN_SEC) {
  for (int sec = seconds; sec >= 1; sec--) {
    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "%s 시작 %d초 전...", stageLabel, sec);
    sendSysLog("calib", "[COUNTDOWN] %s 시작 %d초 전...", stageLabel, sec);
    broadcastTelemetry();
    if (LutCalibrator::waitWithAbortCheck(1000, calibStepCallback)) {
      calibStatusMsg[0] = '\0';
      broadcastTelemetry();
      return false;
    }
  }
  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "%s 시작!", stageLabel);
  sendSysLog("calib", "[COUNTDOWN] %s 시작!", stageLabel);
  broadcastTelemetry();
  return true;
}

/**
 * @brief 캘리브레이션 직전 사용자가 준비 완료 후 보드의 BOOT 버튼(GPIO 0)을 누를 때까지 대기 후 3초 카운트다운 실행
 * @return true: BOOT 버튼 확인 및 카운트다운 완료, false: 취소/비상정지 요청으로 중단됨
 */
bool waitForBootButtonConfirm(const char *shortTitle, const char *logPrompt, const char *stageLabel) {
  isWaitingBootConfirm = true;
  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "%s", shortTitle);
  sendSysLog("calib", "%s", logPrompt);
  broadcastTelemetry();

  // 이전 버튼 눌림이 남아있다면 손을 뗄 때까지 대기
  while (digitalRead(PAUSE_BTN_PIN) == LOW) {
    ws.cleanupClients();
    pollUsbSerialCommands();
    if (pauseToggleRequested) {
      pauseToggleRequested = false;
      isWaitingBootConfirm = false;
      calibStatusMsg[0] = '\0';
      sendSysLog("warn", "[CALIB] 웹 취소 요청으로 캘리브레이션 대기를 종료합니다.");
      broadcastTelemetry();
      return false;
    }
    delay(10);
  }

  unsigned long lastSampleAt = 0;
  unsigned long lastTelAt = 0;

  while (true) {
    unsigned long now = millis();
    ws.cleanupClients();
    pollUsbSerialCommands();

    if (pauseToggleRequested) {
      pauseToggleRequested = false;
      isWaitingBootConfirm = false;
      calibStatusMsg[0] = '\0';
      sendSysLog("warn", "[CALIB] 웹 취소 요청으로 캘리브레이션 대기를 종료합니다.");
      broadcastTelemetry();
      return false;
    }

    if (now - lastSampleAt >= CONTROL_INTERVAL_MS) {
      lastSampleAt = now;
      updateLocalFsrPressure();
      updateFlexRawReadings();
    }

    if (now - lastTelAt >= TELEMETRY_INTERVAL_MS) {
      lastTelAt = now;
      broadcastTelemetry();
    }

    if (digitalRead(PAUSE_BTN_PIN) == LOW) {
      delay(40);
      if (digitalRead(PAUSE_BTN_PIN) == LOW) {
        while (digitalRead(PAUSE_BTN_PIN) == LOW) {
          ws.cleanupClients();
          pollUsbSerialCommands();
          delay(10);
        }
        delay(50);
        // 직후 calibStepCallback()에서 확인용 클릭이 비상 정지로 오인되지 않도록 버튼 상태 초기화
        lastBtnState = HIGH;
        lastBtnPressTime = millis();
        isWaitingBootConfirm = false;
        calibStatusMsg[0] = '\0';
        broadcastTelemetry();
        return runCalibCountdown(stageLabel, CALIB_COUNTDOWN_SEC);
      }
    }
    delay(5);
  }
}

/**
 * @brief FSR 압력 <-> 플렉스 굽힘도 <-> 서보 각도 1:1:1 매칭 요약 로그 출력
 */
void logMatchingSummary(int ch) {
  uint16_t steps = calibrator[ch].lutSteps;
  uint16_t midIdx = (steps >= 2) ? (steps / 2) : 0;
  uint16_t p0   = calibrator[ch].pressureCurve[0];
  uint16_t p50  = calibrator[ch].isPressureCalibrated
                      ? calibrator[ch].pressureCurve[midIdx]
                      : (uint16_t)(calibrator[ch].pressureMax / 2);
  uint16_t p100 = calibrator[ch].pressureMax;
  uint8_t a0    = calibrator[ch].mapRatioToAngle(0.0f);
  uint8_t a50   = calibrator[ch].mapRatioToAngle(0.5f);
  uint8_t a100  = calibrator[ch].mapRatioToAngle(1.0f);
  sendSysLog("calib",
             "[매칭 #%d] 0%%(FSR %u->%u°) | 50%%(FSR %u->%u°) | 100%%(FSR %u->%u°) [%s]",
             ch + 1, p0, a0, p50, a50, p100, a100,
             calibrator[ch].hasFlexProfile ? "플렉스 저항실측" : "arccos");
}

/**
 * @brief 사용자 맞춤형 FSR 압력 곡선(무부하 영점 + 5초 0→100% 연속 램프) 실측 및 서보 LUT(lutSteps) 동일 크기 선형화 LUT 구축
 * @return true: 보정 정상 완료, false: 취소/비상 정지 요청으로 중단됨
 */
bool calibrateFsrRange() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    fingerServo[i].write(calibrator[i].extendLimitAngle);
  }

  if (!waitForBootButtonConfirm(
          "1단계: 발을 센서에서 뗀 뒤 보드의 BOOT 버튼을 누르세요 (영점 측정)",
          "[CALIB FSR] [1단계 영점 준비] 모든 FSR 센서에서 발을 뗀 뒤, 준비 완료되면 보드의 BOOT 버튼(GPIO 0)을 누르세요! (3초 카운트다운 후 측정)",
          "FSR 무부하 영점 측정")) {
    return false;
  }

  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "무부하 영점 측정 중...");
  broadcastTelemetry();

  uint32_t sum[NUM_MOTORS] = {0};
  for (int i = 0; i < FSR_ZERO_SAMPLE_COUNT; i++) {
    for (int ch = 0; ch < NUM_MOTORS; ch++) {
      sum[ch] += readFsrAdc(ch);
    }
    if (LutCalibrator::waitWithAbortCheck(10, calibStepCallback)) {
      calibStatusMsg[0] = '\0';
      return false;
    }
  }
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    fsrZeroOffset[ch] = (uint16_t)(sum[ch] / FSR_ZERO_SAMPLE_COUNT);
    rawFsrAdc[ch] = fsrZeroOffset[ch];
    filteredPressure[ch] = 0.0f;
    currentPressure[ch] = 0;
    sendSysLog("calib", "[CALIB FSR #%d] 무부하 영점 설정 완료: Offset = %u",
               ch + 1, fsrZeroOffset[ch]);
  }

  static uint16_t rampBuf[FSR_RAMP_MAX_SAMPLES];

  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    char shortPrompt[128];
    char logPrompt[224];
    char stageLabel[64];
    snprintf(shortPrompt, sizeof(shortPrompt),
             "2단계: %d번 FSR 5초 연속 가압 준비 완료 시 BOOT 버튼을 누르세요", ch + 1);
    snprintf(logPrompt, sizeof(logPrompt),
             "[CALIB FSR #%d] [2단계 압력 곡선 준비] %d번 FSR을 5초간 0에서 최대 힘까지 일정한 속도로 서서히 밟을 준비가 되면 BOOT 버튼(GPIO 0)을 누르세요! (3초 카운트다운 후 측정)",
             ch + 1, ch + 1);
    snprintf(stageLabel, sizeof(stageLabel), "%d번 FSR 5초 압력 측정", ch + 1);

    if (!waitForBootButtonConfirm(shortPrompt, logPrompt, stageLabel)) {
      return false;
    }

    snprintf(calibStatusMsg, sizeof(calibStatusMsg),
             "%d번 FSR: 5초간 0 → 최대 힘까지 일정한 속도로 밟으세요!", ch + 1);
    sendSysLog("calib",
               "[CALIB FSR #%d] 측정 시작! 지금부터 5초 동안 0에서 최대 힘까지 일정한 속도로 서서히 꾹 밟아주세요!",
               ch + 1);
    broadcastTelemetry();

    unsigned long startMs = millis();
    int lastSecRemain = 5;
    float smoothP = 0.0f;
    uint16_t peakP = 0;
    int sampleCount = 0;

    while ((millis() - startMs < FSR_RAMP_CALIB_MS) && (sampleCount < FSR_RAMP_MAX_SAMPLES)) {
      uint16_t rawVal = readFsrAdc(ch);
      rawFsrAdc[ch] = rawVal;
      int zeroAdj = (int)rawVal - (int)fsrZeroOffset[ch];
      if (zeroAdj < 0)
        zeroAdj = 0;

      smoothP = (0.20f * (float)zeroAdj) + (0.80f * smoothP);
      uint16_t curP = (uint16_t)constrain((int)round(smoothP), 0, 4095);
      rampBuf[sampleCount++] = curP;
      currentPressure[ch] = curP;
      if (curP > peakP) {
        peakP = curP;
      }

      unsigned long elapsed = millis() - startMs;
      int secRemain = 5 - (int)(elapsed / 1000);
      if (secRemain < lastSecRemain && secRemain > 0) {
        lastSecRemain = secRemain;
        sendSysLog("calib", "[CALIB FSR #%d] 측정 중... %d초 남음 (현재=%u, 최고=%u)",
                   ch + 1, secRemain, curP, peakP);
      }

      if (LutCalibrator::waitWithAbortCheck(FSR_RAMP_INTERVAL_MS, calibStepCallback)) {
        calibStatusMsg[0] = '\0';
        return false;
      }
    }

    if (calibrator[ch].buildPressureCurveFromRamp(rampBuf, sampleCount)) {
      config.fsr_max_pressure[ch] = calibrator[ch].pressureMax;
      uint16_t midIdx = (calibrator[ch].lutSteps >= 2) ? (calibrator[ch].lutSteps / 2) : 0;
      sendSysLog("calib",
                 "[CALIB FSR #%d] %u단계 압력 곡선 LUT 완성! (0%%->50%%:%u->100%%:%u, 영점=%u)",
                 ch + 1,
                 calibrator[ch].lutSteps,
                 calibrator[ch].pressureCurve[midIdx],
                 calibrator[ch].pressureMax,
                 fsrZeroOffset[ch]);
      logMatchingSummary(ch);
    } else {
      sendSysLog("warn",
                 "[CALIB FSR #%d] 압력 변화가 충분하지 않아(최고=%u < %u) 기존 압력 곡선/상한(%u)을 유지합니다.",
                 ch + 1, peakP, MIN_VALID_PRESSURE_MAX, calibrator[ch].pressureMax);
    }
  }

  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "측정 완료! 발을 떼세요 (1초 후 재개)");
  sendSysLog("calib", "[CALIB FSR] 측정 완료! 발을 떼세요. 1초 후 정상 구동을 재개합니다...");
  broadcastTelemetry();
  if (LutCalibrator::waitWithAbortCheck(1000, calibStepCallback)) {
    calibStatusMsg[0] = '\0';
    return false;
  }

  calibStatusMsg[0] = '\0';
  for (int ch = 0; ch < NUM_MOTORS; ch++) {
    filteredPressure[ch] = 0.0f;
    currentPressure[ch] = 0;
  }
  return true;
}

/**
 * @brief 캘리브레이션 진입 시 웹 가상 압력 제어 모드가 켜져 있다면 안전하게 해제
 */
void disableWebSimIfActive() {
  if (!webSimEnabled)
    return;
  webSimEnabled = false;
  for (int i = 0; i < NUM_MOTORS; i++) {
    webSimPressure[i] = 0;
    webSimBlock[i] = false;
  }
  sendSysLog("info", "[SIM] 캘리브레이션 시작 -> 웹 가상 압력 제어 모드 자동 해제");
}

/**
 * @brief 다중 모터 순차 캘리브레이션 (+ 선택적 사용자 FSR 5초 압력 곡선 보정) 수행
 */
void runSystemCalibration(bool includeFsr = true) {
  isCalibratingNow = true;
  broadcastTelemetry();

  if (!waitForBootButtonConfirm(
          "모터 한계각 스윕 준비 완료 시 보드의 BOOT 버튼을 누르세요",
          "[CALIB] [모터 스윕 준비] 손가락이 자유롭게 움직일 수 있게 준비한 뒤, 보드의 BOOT 버튼(GPIO 0)을 누르세요! (3초 카운트다운 후 스윕)",
          "모터 한계각 탐색")) {
    isCalibratingNow = false;
    broadcastConfig();
    broadcastTelemetry();
    return;
  }

  snprintf(calibStatusMsg, sizeof(calibStatusMsg), "모터 한계각 및 플렉스 선형화 스윕 진행 중...");
  broadcastTelemetry();

#if NUM_MOTORS >= 2
  sendSysLog("calib", "[CALIB] 듀얼 모터 순차 캘리브레이션 시작 (2번 모터[3번 마디] -> 1번 모터[1·2번 마디])");
  fingerServo[MOTOR_OUTER_IDX].write(90);
  if (LutCalibrator::waitWithAbortCheck(300, calibStepCallback)) {
    sendSysLog("warn", "[CALIB] 비상 정지 요청으로 캘리브레이션이 중단되었습니다.");
    calibStatusMsg[0] = '\0';
    isCalibratingNow = false;
    broadcastConfig();
    broadcastTelemetry();
    return;
  }

  if (!calibrator[MOTOR_BASE_IDX].runFullFlexCalibration(
          fingerServo[MOTOR_BASE_IDX], calibStepCallback)) {
    sendSysLog("warn", "[CALIB #2] 중단됨 -> 기존 한계각 및 LUT를 보존합니다.");
    calibStatusMsg[0] = '\0';
    isCalibratingNow = false;
    broadcastConfig();
    broadcastTelemetry();
    return;
  }
  config.extend_limit_angle[MOTOR_BASE_IDX] = calibrator[MOTOR_BASE_IDX].extendLimitAngle;
  config.flex_limit_angle[MOTOR_BASE_IDX] = calibrator[MOTOR_BASE_IDX].flexLimitAngle;
  sendSysLog("calib", "[CALIB #2] 3번 마디 완료: 가동범위 %u° ~ %u° (%u단계 LUT, 보정=%s)",
             calibrator[MOTOR_BASE_IDX].extendLimitAngle,
             calibrator[MOTOR_BASE_IDX].flexLimitAngle,
             calibrator[MOTOR_BASE_IDX].lutSteps,
             calibrator[MOTOR_BASE_IDX].isCalibrated ? "성공" : "기본값");

  if (!calibrator[MOTOR_OUTER_IDX].runFullFlexCalibration(
          fingerServo[MOTOR_OUTER_IDX], calibStepCallback)) {
    sendSysLog("warn", "[CALIB #1] 중단됨 -> 1번 모터 기존 보정 데이터를 보존합니다.");
    calibStatusMsg[0] = '\0';
    isCalibratingNow = false;
    broadcastConfig();
    broadcastTelemetry();
    return;
  }
  config.extend_limit_angle[MOTOR_OUTER_IDX] = calibrator[MOTOR_OUTER_IDX].extendLimitAngle;
  config.flex_limit_angle[MOTOR_OUTER_IDX] = calibrator[MOTOR_OUTER_IDX].flexLimitAngle;
  sendSysLog("calib", "[CALIB #1] 1·2번 마디 완료: 가동범위 %u° ~ %u° (%u단계 LUT, 보정=%s)",
             calibrator[MOTOR_OUTER_IDX].extendLimitAngle,
             calibrator[MOTOR_OUTER_IDX].flexLimitAngle,
             calibrator[MOTOR_OUTER_IDX].lutSteps,
             calibrator[MOTOR_OUTER_IDX].isCalibrated ? "성공" : "기본값");
#else
  sendSysLog("calib", "[CALIB] 단일 모터 캘리브레이션 시작...");
  if (!calibrator[0].runFullFlexCalibration(fingerServo[0], calibStepCallback)) {
    sendSysLog("warn", "[CALIB #1] 중단됨 -> 기존 한계각 및 LUT를 보존합니다.");
    calibStatusMsg[0] = '\0';
    isCalibratingNow = false;
    broadcastConfig();
    broadcastTelemetry();
    return;
  }
  config.extend_limit_angle[0] = calibrator[0].extendLimitAngle;
  config.flex_limit_angle[0] = calibrator[0].flexLimitAngle;
  sendSysLog("calib", "[CALIB #1] 완료: 가동범위 %u° ~ %u° (%u단계 LUT, 보정=%s)",
             calibrator[0].extendLimitAngle, calibrator[0].flexLimitAngle,
             calibrator[0].lutSteps,
             calibrator[0].isCalibrated ? "성공" : "기본값");
#endif

  bool allCalibrated = true;
  for (int i = 0; i < NUM_MOTORS; i++) {
    servoTargetAngle[i] = calibrator[i].extendLimitAngle;
    fingerServo[i].write(servoTargetAngle[i]);
    slackOffset[i] = 0.0f;
    prevDemandSign[i] = 0;
    prevMeasuredAngle[i] = calibrator[i].extendLimitAngle;
    if (!calibrator[i].isCalibrated) {
      allCalibrated = false;
    }
  }

  if (includeFsr) {
    if (!calibrateFsrRange()) {
      sendSysLog("warn", "[CALIB FSR] 취소/비상 정지 요청으로 압력 캘리브레이션이 중단되었습니다.");
      calibStatusMsg[0] = '\0';
      isCalibratingNow = false;
      broadcastConfig();
      broadcastTelemetry();
      return;
    }
  } else {
    for (int i = 0; i < NUM_MOTORS; i++) {
      logMatchingSummary(i);
    }
  }

  calibStatusMsg[0] = '\0';
  isCalibratingNow = false;
  if (allCalibrated || includeFsr) {
    saveSettings();
  }
  broadcastConfig();
  broadcastTelemetry();
}

// NVS 설정 로드 및 저장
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
    bool ok = calibrator[i].loadFromNvs(prefs);
    config.extend_limit_angle[i] = calibrator[i].extendLimitAngle;
    config.flex_limit_angle[i] = calibrator[i].flexLimitAngle;
    config.fsr_max_pressure[i] = calibrator[i].pressureMax;
    if (!ok)
      allLoaded = false;
  }
  return allLoaded;
}

void saveSettings() {
  prefs.putFloat("alpha", config.ema_alpha);
  prefs.putFloat("max_step", config.max_step_alpha);
  prefs.putFloat("exp_k", config.exp_curve_k);
  prefs.putFloat("gamma", config.coupling_gamma);
  prefs.putUChar("stl_cut", config.stall_cutoff_demand);
  prefs.putUChar("stl_safe", config.stall_safe_demand);
  prefs.putUInt("stl_ms", config.stall_protect_ms);

  for (int i = 0; i < NUM_MOTORS; i++) {
    calibrator[i].saveToNvs(prefs);
  }
  sendSysLog("info",
             "[NVS] 파라미터(α=%.2f, max=%.1f°, k=%.2f, γ=%.2f, "
             "제한=%u°/%lums, Pmax1=%u) 및 LUT 영구 저장 완료",
             config.ema_alpha, config.max_step_alpha, config.exp_curve_k,
             config.coupling_gamma, config.stall_safe_demand,
             (unsigned long)config.stall_protect_ms,
             calibrator[MOTOR_OUTER_IDX].pressureMax);
}

// 웹소켓 및 USB 시리얼 공통 JSON 명령 처리기
void executeCommandDoc(JsonDocument &doc, bool fromUsb = false) {
  if (fromUsb) {
    usbSerialClientActive = true;
    lastUsbClientSeenMs = millis();
  }

  const char *cmd = doc["cmd"];
  if (!cmd)
    return;

  if (strcmp(cmd, "ping") == 0) {
    return;
  } else if (strcmp(cmd, "disconnect_usb") == 0) {
    usbSerialClientActive = false;
    if (webSimEnabled && ws.count() == 0) {
      webSimEnabled = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        webSimPressure[i] = 0;
        webSimBlock[i] = false;
      }
    }
    return;
  }

  const bool calibBusy = isCalibratingNow || isWaitingBootConfirm ||
                         calibRequested || flexCalibRequested ||
                         fsrCalibRequested;

  if (strcmp(cmd, "set_alpha") == 0) {
    config.ema_alpha = constrain(doc["val"].as<float>(), 0.05f, 0.95f);
    sendSysLog("info",
               "[PARAM] 발 압력 EMA 필터 계수(ema_alpha) = %.2f 즉시 적용",
               config.ema_alpha);
  } else if (strcmp(cmd, "set_max_step") == 0) {
    config.max_step_alpha = constrain(doc["val"].as<float>(), 1.0f, 90.0f);
    sendSysLog("info",
               "[PARAM] 지수함수 최대 변화량(max_step_alpha) = %.1f° 적용",
               config.max_step_alpha);
  } else if (strcmp(cmd, "set_exp_k") == 0) {
    config.exp_curve_k = constrain(doc["val"].as<float>(), 0.1f, 8.0f);
    sendSysLog("info", "[PARAM] 지수함수 곡률 상수(exp_curve_k) = %.2f 적용",
               config.exp_curve_k);
  } else if (strcmp(cmd, "set_gamma") == 0) {
    config.coupling_gamma = constrain(doc["val"].as<float>(), 0.0f, 1.0f);
    sendSysLog(
        "info",
        "[PARAM] 3번 마디 전향 간섭 보상 계수(coupling_gamma) = %.2f 적용",
        config.coupling_gamma);
  } else if (strcmp(cmd, "set_stall_params") == 0) {
    if (doc.containsKey("safe")) {
      config.stall_safe_demand =
          (uint8_t)constrain(doc["safe"].as<int>(), 30, 175);
    }
    if (doc.containsKey("cutoff")) {
      config.stall_cutoff_demand = (uint8_t)constrain(
          doc["cutoff"].as<int>(), (int)config.stall_safe_demand, 180);
    } else {
      config.stall_cutoff_demand =
          (uint8_t)constrain((int)config.stall_safe_demand + 10, 40, 180);
    }
    if (doc.containsKey("ms")) {
      config.stall_protect_ms =
          (uint32_t)constrain(doc["ms"].as<long>(), 500L, 30000L);
    }
    sendSysLog(
        "info",
        "[PARAM] 과부하 제한 설정: 감지>%u°, 제한각도=%u°, 제한시간=%lums",
        config.stall_cutoff_demand, config.stall_safe_demand,
        (unsigned long)config.stall_protect_ms);
  } else if (strcmp(cmd, "set_fsr_max") == 0) {
    int ch = doc["ch"] | 1;
    int idx = constrain(ch - 1, 0, NUM_MOTORS - 1);
    int val = constrain(doc["val"] | DEFAULT_PRESSURE_MAX, MIN_VALID_PRESSURE_MAX, 4095);
    calibrator[idx].setPressureMax((uint16_t)val);
    config.fsr_max_pressure[idx] = calibrator[idx].pressureMax;
    sendSysLog("info", "[PARAM] %d번 FSR 최대 압력 기준값(pressureMax) = %u 적용",
               idx + 1, calibrator[idx].pressureMax);
    broadcastConfig();
  } else if (strcmp(cmd, "get_config") == 0) {
    broadcastConfig();
    if (fromUsb) {
      broadcastTelemetry();
    }
  } else if (strcmp(cmd, "toggle_pause") == 0) {
    pauseToggleRequested = true;
  } else if (strcmp(cmd, "reset_lut") == 0) {
    if (calibBusy) {
      sendSysLog("warn", "[CALIB] 이미 캘리브레이션이 진행/대기 중입니다. 먼저 완료하거나 취소하세요.");
    } else {
      resetLutRequested = true;
    }
  } else if (strcmp(cmd, "start_calib") == 0) {
    if (calibBusy) {
      sendSysLog("warn", "[CALIB] 이미 캘리브레이션이 진행/대기 중입니다. 먼저 완료하거나 취소하세요.");
    } else {
      calibRequested = true;
    }
  } else if (strcmp(cmd, "calib_flex") == 0) {
    if (calibBusy) {
      sendSysLog("warn", "[CALIB] 이미 캘리브레이션이 진행/대기 중입니다. 먼저 완료하거나 취소하세요.");
    } else {
      flexCalibRequested = true;
    }
  } else if (strcmp(cmd, "calib_fsr") == 0) {
    if (calibBusy) {
      sendSysLog("warn", "[CALIB] 이미 캘리브레이션이 진행/대기 중입니다. 먼저 완료하거나 취소하세요.");
    } else {
      fsrCalibRequested = true;
    }
  } else if (strcmp(cmd, "zero_fsr") == 0) {
    if (calibBusy) {
      sendSysLog("warn", "[CALIB] 이미 캘리브레이션이 진행/대기 중입니다. 먼저 완료하거나 취소하세요.");
    } else {
      fsrZeroRequested = true;
    }
  } else if (strcmp(cmd, "zero_flex") == 0) {
    if (calibBusy) {
      sendSysLog("warn", "[CALIB] 이미 캘리브레이션이 진행/대기 중입니다. 먼저 완료하거나 취소하세요.");
    } else {
      flexZeroRequested = true;
    }
  } else if (strcmp(cmd, "save_nvs") == 0) {
    saveNvsRequested = true;
  } else if (strcmp(cmd, "set_sim") == 0) {
    bool prevSim = webSimEnabled;
    bool en = doc["enable"] | false;
    if (en) {
      int p1Val = constrain(doc["p1"] | 0, 0, 4095);
      webSimPressure[MOTOR_OUTER_IDX] = (uint16_t)p1Val;
      webSimBlock[MOTOR_OUTER_IDX] = (bool)(doc["b1"] | false);
#if NUM_MOTORS >= 2
      int p2Val = constrain(doc["p2"] | 0, 0, 4095);
      webSimPressure[MOTOR_BASE_IDX] = (uint16_t)p2Val;
      webSimBlock[MOTOR_BASE_IDX] = (bool)(doc["b2"] | false);
#endif
      webSimEnabled = true;
      if (!prevSim) {
        sendSysLog("warn",
                   "[SIM] 웹 가상 압력 제어 모드 활성화 (실제 서보모터 연동)");
      }
    } else {
      webSimEnabled = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        webSimPressure[i] = 0;
        webSimBlock[i] = false;
      }
      if (prevSim) {
        sendSysLog("info",
                   "[SIM] 웹 가상 압력 제어 모드 해제 -> 유선 직결 FSR 입력 복귀");
      }
    }
  }
}

/**
 * @brief USB 시리얼 포트에서 들어오는 웹 대시보드 JSON 또는 텍스트 명령을 논블로킹으로 수신 처리
 */
void pollUsbSerialCommands() {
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
        while (*start == ' ' || *start == '\t') {
          start++;
        }
        size_t len = strlen(start);
        while (len > 0 && (start[len - 1] == ' ' || start[len - 1] == '\t')) {
          start[--len] = '\0';
        }
        if (len > 0) {
          DynamicJsonDocument doc(512);
          if (start[0] == '{') {
            DeserializationError err = deserializeJson(doc, start, len);
            if (!err) {
              executeCommandDoc(doc, true);
            }
          } else {
            doc["cmd"] = start;
            executeCommandDoc(doc, true);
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

// WebSocket 이벤트 핸들러 (async_tcp 태스크 컨텍스트에서 실행되므로
// 서보/플래시/블로킹 작업은 메인 loop() 플래그로 위임)
void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->final && info->index == 0 && info->len == len &&
      info->opcode == WS_TEXT) {
    DynamicJsonDocument doc(512);
    DeserializationError err = deserializeJson(doc, (const char *)data, len);
    if (err)
      return;
    executeCommandDoc(doc, false);
  }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    broadcastConfig();
    sendSysLog("info", "[WS] 웹 대시보드 클라이언트 연결됨 (ID: %u)",
               client->id());
    if (isWaitingBootConfirm && calibStatusMsg[0] != '\0') {
      sendSysLog("calib", "[대기중] %s", calibStatusMsg);
      broadcastTelemetry();
    }
  } else if (type == WS_EVT_DISCONNECT) {
    if (webSimEnabled && ws.count() == 0 && !usbSerialClientActive) {
      webSimEnabled = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        webSimPressure[i] = 0;
        webSimBlock[i] = false;
      }
      Serial.println(
          "[SIM] 웹 클라이언트 연결 종료 -> 가상 압력 모드 자동 해제");
    }
  } else if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

// 실시간 텔레메트리 웹 브로드캐스트 (Wi-Fi WebSocket 및 USB 웹 시리얼)
void broadcastTelemetry() {
  if (ws.count() == 0 && !usbSerialClientActive)
    return;

  StaticJsonDocument<1792> doc;
  doc["type"] = "telemetry";
  doc["motors"] = NUM_MOTORS;
  doc["sim"] = (bool)webSimEnabled;

  // 1번 모터 (바깥쪽 1, 2번 마디) 상태
  bool useSimVal = webSimEnabled && !isCalibratingNow;
  doc["p"] = useSimVal ? webSimPressure[MOTOR_OUTER_IDX]
                       : currentPressure[MOTOR_OUTER_IDX];
  doc["fsr_raw"] = rawFsrAdc[MOTOR_OUTER_IDX];
  doc["flex_adc"] = rawFlexAdc[MOTOR_OUTER_IDX];
  doc["flex_ok"] = flexSensorValid[MOTOR_OUTER_IDX];
  doc["fext"] = calibrator[MOTOR_OUTER_IDX].flexAdcExtend;
  doc["fflx"] = calibrator[MOTOR_OUTER_IDX].flexAdcFlex;
  doc["pmax1"] = calibrator[MOTOR_OUTER_IDX].pressureMax;
  doc["pcal1"] = calibrator[MOTOR_OUTER_IDX].isPressureCalibrated;
  doc["zero1"] = fsrZeroOffset[MOTOR_OUTER_IDX];
  doc["des"] = desiredAngle[MOTOR_OUTER_IDX];
  doc["a"] = currentAngle[MOTOR_OUTER_IDX];
  doc["dem"] = angleDemand[MOTOR_OUTER_IDX];
  doc["step"] = appliedAlpha[MOTOR_OUTER_IDX];
  doc["target"] = servoTargetAngle[MOTOR_OUTER_IDX];
  doc["ext"] = calibrator[MOTOR_OUTER_IDX].extendLimitAngle;
  doc["flx"] = calibrator[MOTOR_OUTER_IDX].flexLimitAngle;
  doc["cal"] = calibrator[MOTOR_OUTER_IDX].isCalibrated;
  doc["stall"] = isStallProtected[MOTOR_OUTER_IDX];

#if NUM_MOTORS >= 2
  // 2번 모터 (손날 쪽 3번 마디) 상태
  doc["p2"] = useSimVal ? webSimPressure[MOTOR_BASE_IDX]
                        : currentPressure[MOTOR_BASE_IDX];
  doc["fsr_raw2"] = rawFsrAdc[MOTOR_BASE_IDX];
  doc["flex_adc2"] = rawFlexAdc[MOTOR_BASE_IDX];
  doc["flex_ok2"] = flexSensorValid[MOTOR_BASE_IDX];
  doc["fext2"] = calibrator[MOTOR_BASE_IDX].flexAdcExtend;
  doc["fflx2"] = calibrator[MOTOR_BASE_IDX].flexAdcFlex;
  doc["pmax2"] = calibrator[MOTOR_BASE_IDX].pressureMax;
  doc["pcal2"] = calibrator[MOTOR_BASE_IDX].isPressureCalibrated;
  doc["zero2"] = fsrZeroOffset[MOTOR_BASE_IDX];
  doc["des2"] = desiredAngle[MOTOR_BASE_IDX];
  doc["a2"] = currentAngle[MOTOR_BASE_IDX];
  doc["dem2"] = angleDemand[MOTOR_BASE_IDX];
  doc["step2"] = appliedAlpha[MOTOR_BASE_IDX];
  doc["pure2"] = rawPureAlpha[MOTOR_BASE_IDX];
  doc["target2"] = servoTargetAngle[MOTOR_BASE_IDX];
  doc["ext2"] = calibrator[MOTOR_BASE_IDX].extendLimitAngle;
  doc["flx2"] = calibrator[MOTOR_BASE_IDX].flexLimitAngle;
  doc["cal2"] = calibrator[MOTOR_BASE_IDX].isCalibrated;
  doc["stall2"] = isStallProtected[MOTOR_BASE_IDX];
#endif

  // 시스템 공통 상태
  doc["paused"] = isPaused;
  doc["calibrating"] = isCalibratingNow;
  doc["calib_wait"] = isWaitingBootConfirm;
  doc["calib_msg"] = calibStatusMsg;

  String output;
  serializeJson(doc, output);
  if (ws.count() > 0) {
    ws.textAll(output);
  }
  if (usbSerialClientActive) {
    sendUsbJson(output);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n==========================================");
  Serial.printf("  여섯 번째 손가락 - 팔 구동부 통합 기동 (%d모터)\n",
                NUM_MOTORS);
  Serial.println("==========================================");

  // 핀 초기화 (플렉스/FSR 센서 ADC, 일시정지 버튼, 상태 LED)
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PAUSE_BTN_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);

  // 채널별 센서 및 서보 모터 초기화 (PDI-6221MG)
  for (int i = 0; i < NUM_MOTORS; i++) {
    pinMode(FLEX_PINS[i], INPUT);
    pinMode(FSR_PINS[i], INPUT);
    calibrator[i].configure(FLEX_PINS[i], NVS_PREFIX[i], i + 1);

    ESP32PWM::allocateTimer(i);
    fingerServo[i].setPeriodHertz(50);
    fingerServo[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
  }

  // NVS에서 LUT, 한계 각도 및 사용자 압력 곡선 로드 (부팅 시 즉시 스윕하지 않고 안전 대기)
  bool hasSavedLut = loadSettings();
  for (int i = 0; i < NUM_MOTORS; i++) {
    servoTargetAngle[i] = calibrator[i].extendLimitAngle;
    prevMeasuredAngle[i] = calibrator[i].extendLimitAngle;
    fingerServo[i].write(servoTargetAngle[i]);
  }
  if (!hasSavedLut) {
    Serial.println("[INIT] 저장된 LUT가 없습니다. arccos 기본값을 사용하며, 준비 완료 후 웹 대시보드에서 캘리브레이션을 시작할 수 있습니다.");
  }

  // LittleFS 마운트
  LittleFS.begin(true);

  // Wi-Fi SoftAP 단독 초기화
  WiFi.mode(WIFI_AP);
  WiFi.softAP("Sixth-Finger-AP", "", WIFI_AP_CHANNEL);

  // Wi-Fi SoftAP 활성화 상태의 3.3V 기준선에 맞춰 유선 FSR 무부하 영점 및 플렉스 기본상태 기준점 측정
  calibrateFsrZeroOffset();
  calibrateFlexZeroOffset(false);

  // 웹서버 시작
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();
  lastControlTime = millis();
}

void loop() {
  unsigned long now = millis();
  ws.cleanupClients();
  pollUsbSerialCommands();

  if (usbSerialClientActive &&
      (now - lastUsbClientSeenMs > USB_CLIENT_TIMEOUT_MS)) {
    usbSerialClientActive = false;
  }

  // 모든 웹 클라이언트(Wi-Fi/USB) 연결이 끊겼다면 가상 압력 제어 모드를 즉시 해제해 안전 복귀
  if (webSimEnabled && ws.count() == 0 && !usbSerialClientActive) {
    webSimEnabled = false;
    for (int i = 0; i < NUM_MOTORS; i++) {
      webSimPressure[i] = 0;
      webSimBlock[i] = false;
    }
    Serial.println("[SIM] 웹 클라이언트 없음 감지 -> 가상 압력 모드 자동 해제");
  }

  // 0-A. 일시정지/잠금 버튼(GPIO 0) 및 비동기 웹소켓 명령 플래그 처리
  checkPauseButton();

  if (pauseToggleRequested) {
    pauseToggleRequested = false;
    togglePauseState();
  }

  if (resetLutRequested) {
    resetLutRequested = false;
    for (int i = 0; i < NUM_MOTORS; i++) {
      calibrator[i].generateArccosLut();
      slackOffset[i] = 0.0f;
      prevDemandSign[i] = 0;
    }
    sendSysLog(
        "warn",
        "[LUT] 모든 채널이 역코사인(arccos) 기본 LUT로 복원되었습니다.");
    broadcastConfig();
  }

  if (saveNvsRequested) {
    saveNvsRequested = false;
    saveSettings();
  }

  if (fsrZeroRequested) {
    fsrZeroRequested = false;
    calibrateFsrZeroOffset();
    broadcastConfig();
    broadcastTelemetry();
    lastControlTime = millis();
  }

  if (flexZeroRequested) {
    flexZeroRequested = false;
    calibrateFlexZeroOffset(true);
    broadcastConfig();
    broadcastTelemetry();
    lastControlTime = millis();
  }

  // 0-B. 사용자 FSR 압력 범위 단독 보정 요청 처리
  if (fsrCalibRequested) {
    fsrCalibRequested = false;
    disableWebSimIfActive();
    if (isPaused)
      togglePauseState();
    isCalibratingNow = true;
    broadcastTelemetry();
    bool ok = calibrateFsrRange();
    isCalibratingNow = false;
    if (ok) {
      saveSettings();
    } else {
      sendSysLog("warn", "[CALIB FSR] 비상 정지 요청으로 압력 캘리브레이션이 중단되었습니다.");
    }
    broadcastConfig();
    broadcastTelemetry();
    lastControlTime = millis();
    return;
  }

  // 0-B2. 모터 한계각(플렉스) 단독 재캘리브레이션 요청 처리
  if (flexCalibRequested) {
    flexCalibRequested = false;
    disableWebSimIfActive();
    if (isPaused)
      togglePauseState();
    runSystemCalibration(false);
    lastControlTime = millis();
    return;
  }

  // 0-C. 전체 캘리브레이션 (플렉스 한계각 + 사용자 압력 범위) 요청 처리
  if (calibRequested) {
    calibRequested = false;
    disableWebSimIfActive();
    if (isPaused)
      togglePauseState();
    runSystemCalibration(true);
    lastControlTime = millis();
    return;
  }

  // 20ms(50Hz) 주기로 서보모터 제어 루프 실행
  if (now - lastControlTime >= CONTROL_INTERVAL_MS) {
    lastControlTime = now;

    // 0-D. 유선 직결 FSR 압력 센서 상시 샘플링 및 EMA 필터링
    updateLocalFsrPressure();

    // 1. 각 플렉스 센서를 통해 현재 실제 마디 각도(currentAngle) 측정
    for (int i = 0; i < NUM_MOTORS; i++) {
      uint16_t flexAdc = calibrator[i].readFlexAdc();
      rawFlexAdc[i] = flexAdc;
      flexSensorValid[i] = calibrator[i].isFlexSensorValid(flexAdc);
      if (webSimEnabled && webSimBlock[i]) {
        continue;
      }
      if (flexSensorValid[i]) {
        currentAngle[i] = calibrator[i].readCurrentServoAngle(flexAdc);
      } else {
        currentAngle[i] = servoTargetAngle[i];
      }
    }

    // [일시정지/잠금 모드 체크] 잠금 상태면 모터 제어를 건너뛰어 대기 상태 유지
    if (isPaused) {
      for (int i = 0; i < NUM_MOTORS; i++) {
        prevMeasuredAngle[i] = currentAngle[i];
      }
      return;
    }

    // 2. 압력 -> 목표 각도 LUT 변환 (0 ~ pressureMax 스케일 적용)
    for (int i = 0; i < NUM_MOTORS; i++) {
      uint16_t activePressure =
          webSimEnabled ? webSimPressure[i] : currentPressure[i];
      desiredAngle[i] = calibrator[i].mapPressureToAngle(activePressure);

      // 3. 채널별 '각도 변화 요구치(angleDemand)' 및 가동 범위 정규화 요구치(effectiveDemand) 산출
      angleDemand[i] = (int16_t)desiredAngle[i] - (int16_t)currentAngle[i];

      int16_t span = (int16_t)calibrator[i].flexLimitAngle -
                     (int16_t)calibrator[i].extendLimitAngle;
      if (span < 18)
        span = 18;
      int16_t effectiveDemand = (int16_t)constrain(
          (int)round((float)angleDemand[i] * 180.0f / (float)span), -180, 180);

      // 4. 채널별 양방향 과부하(Stall) 커트라인 검사 (정규화 요구치 절댓값 기준)
      if (abs(effectiveDemand) > (int16_t)config.stall_cutoff_demand) {
        if (highDemandStartTime[i] == 0) {
          highDemandStartTime[i] = now;
        } else if (now - highDemandStartTime[i] >= config.stall_protect_ms) {
          if (!isStallProtected[i]) {
            isStallProtected[i] = true;
            sendSysLog("warn",
                       "[STALL #%d] 정규화 요구치 %u° 초과 %lums 지속 -> 안전 요구치 "
                       "±%u°로 자동 제한",
                       i + 1, config.stall_cutoff_demand,
                       (unsigned long)config.stall_protect_ms,
                       config.stall_safe_demand);
          }
          int16_t sign = (effectiveDemand > 0) ? 1 : -1;
          effectiveDemand = sign * (int16_t)config.stall_safe_demand;
          angleDemand[i] =
              (int16_t)round((float)effectiveDemand * (float)span / 180.0f);
        }
      } else {
        if (isStallProtected[i]) {
          sendSysLog("info", "[STALL #%d] 과부하 보호 해제 -> 정상 요구치 복귀",
                     i + 1);
        }
        highDemandStartTime[i] = 0;
        isStallProtected[i] = false;
      }

      // 5-A. 각 모터의 순수 지수함수적 변화량(rawPureAlpha) 산출
      rawPureAlpha[i] = computeExponentialAlpha(effectiveDemand);

      // 5-B. 목표 각도 근접 미세 구간(0 < |angleDemand| <= 20도)에서의 마찰/유격 보상
      int8_t curSign = (angleDemand[i] > 0) ? 1 : ((angleDemand[i] < 0) ? -1 : 0);
      if (curSign == 0 ||
          (prevDemandSign[i] != 0 && curSign != prevDemandSign[i]) ||
          abs(angleDemand[i]) > SLACK_COMP_ZONE_DEG || isStallProtected[i]) {
        slackOffset[i] = 0.0f;
      } else if (currentAngle[i] == prevMeasuredAngle[i]) {
        slackOffset[i] += (float)curSign * SLACK_COMP_STEP_DEG;
        slackOffset[i] =
            constrain(slackOffset[i], -SLACK_COMP_MAX_DEG, SLACK_COMP_MAX_DEG);
      }
      prevDemandSign[i] = curSign;
      prevMeasuredAngle[i] = currentAngle[i];
    }

    // 5-C. 1번 모터(바깥쪽 1, 2번 마디) 이동 목표 각도 산출
    int16_t alpha1 = rawPureAlpha[MOTOR_OUTER_IDX];
    int16_t slack1 = (int16_t)round(slackOffset[MOTOR_OUTER_IDX]);
    appliedAlpha[MOTOR_OUTER_IDX] = alpha1 + slack1;
    int16_t nextServo1 =
        (int16_t)currentAngle[MOTOR_OUTER_IDX] + appliedAlpha[MOTOR_OUTER_IDX];
    servoTargetAngle[MOTOR_OUTER_IDX] = (uint8_t)constrain(
        nextServo1, (int16_t)calibrator[MOTOR_OUTER_IDX].extendLimitAngle,
        (int16_t)calibrator[MOTOR_OUTER_IDX].flexLimitAngle);

#if NUM_MOTORS >= 2
    // 5-D. 2번 모터(손날 쪽 3번 마디) 전향 교차 결합 보상(Feedforward Decoupling)
    int16_t couplingComp =
        (int16_t)round(config.coupling_gamma * (float)alpha1);
    int16_t slack2 = (int16_t)round(slackOffset[MOTOR_BASE_IDX]);
    int16_t alpha2_final =
        rawPureAlpha[MOTOR_BASE_IDX] + slack2 - couplingComp;
    appliedAlpha[MOTOR_BASE_IDX] = alpha2_final;

    int16_t baseAngle2 = (int16_t)currentAngle[MOTOR_BASE_IDX];
    int16_t target2 = (int16_t)desiredAngle[MOTOR_BASE_IDX];
    int16_t prevServo2 = (int16_t)servoTargetAngle[MOTOR_BASE_IDX];

    // (a) 외력(1번 모터 장력 등)에 의해 3번 마디가 목표 각도(desiredAngle[1]) 너머로 끌려갔을 때 기준점 고정
    if ((alpha1 > 0 && baseAngle2 > target2 && prevServo2 <= target2) ||
        (alpha1 < 0 && baseAngle2 < target2 && prevServo2 >= target2)) {
      baseAngle2 = target2;
    }

    // (b) 전향 간섭 보상항(-γ·α1)으로 인해 2번 모터가 목표 각도 반대쪽으로 계속 걸어 내려가는 역주행 차단
    if (((int32_t)angleDemand[MOTOR_BASE_IDX] * (int32_t)alpha2_final <= 0) &&
        ((alpha2_final < 0 && baseAngle2 <= target2) ||
         (alpha2_final > 0 && baseAngle2 >= target2))) {
      baseAngle2 = target2;
    }

    int16_t nextServo2 = baseAngle2 + alpha2_final;
    servoTargetAngle[MOTOR_BASE_IDX] = (uint8_t)constrain(
        nextServo2, (int16_t)calibrator[MOTOR_BASE_IDX].extendLimitAngle,
        (int16_t)calibrator[MOTOR_BASE_IDX].flexLimitAngle);
#endif

    // 6. 모든 서보모터 동시 PWM 출력 (양방향 왕복 와이어 구동)
    for (int i = 0; i < NUM_MOTORS; i++) {
      fingerServo[i].write(servoTargetAngle[i]);
    }
  }

  // 실시간 텔레메트리 웹 브로드캐스트 (100ms 주기)
  static unsigned long lastTelemetryTime = 0;
  if (now - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = now;
    broadcastTelemetry();
  }

  // USB 시리얼 모니터용 1초 주기 원시 ADC 진단 출력 (웹 시리얼 연결 중에는 JSON 대역폭 보호를 위해 생략)
  static unsigned long lastSerialAdcTime = 0;
  if (!isCalibratingNow && !isWaitingBootConfirm && !usbSerialClientActive &&
      (now - lastSerialAdcTime >= 1000)) {
    lastSerialAdcTime = now;
#if NUM_MOTORS >= 2
    Serial.printf("[ADC] FSR1(raw=%u,zero=%u,p=%u) FLEX1(adc=%u,%s,%u°) | FSR2(raw=%u,zero=%u,p=%u) FLEX2(adc=%u,%s,%u°)\n",
                  rawFsrAdc[0], fsrZeroOffset[0], currentPressure[0],
                  rawFlexAdc[0], flexSensorValid[0] ? "OK" : "ERR", currentAngle[0],
                  rawFsrAdc[1], fsrZeroOffset[1], currentPressure[1],
                  rawFlexAdc[1], flexSensorValid[1] ? "OK" : "ERR", currentAngle[1]);
#else
    Serial.printf("[ADC] FSR1(raw=%u,zero=%u,p=%u) | FLEX1(adc=%u,%s,%u°)\n",
                  rawFsrAdc[0], fsrZeroOffset[0], currentPressure[0],
                  rawFlexAdc[0], flexSensorValid[0] ? "OK" : "ERR", currentAngle[0]);
#endif
  }
}
