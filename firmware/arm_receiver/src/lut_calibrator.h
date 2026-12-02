/**
 * @file lut_calibrator.h
 * @brief 양방향(0->180° / 180->0°) 와이어 유격 보상 플렉스-서보-FSR 1:1:1 LUT 엔진 (Arduino Uno 최적화)
 * @details 1. 아크코사인(arccos) 기본 LUT 제거, 반드시 캘리브레이션 완료된 1:1:1 양방향 LUT로만 구동
 *          2. 0.5초당 1° 양방향 스윕 및 5° 매듭(37-knot) 정수 보간 압축 LUT로 SRAM/Flash 대폭 절감
 *          3. avr/eeprom.h 직접 블록 저장 + CRC-16 무결성 검증
 */

#ifndef LUT_CALIBRATOR_H
#define LUT_CALIBRATOR_H

#include <Arduino.h>
#include <avr/eeprom.h>
#include <avr/pgmspace.h>
// [UNO 전환: ESP32 전용 라이브러리 비활성화]
// #include <ESP32Servo.h>
// #include <Preferences.h>
#include "uno_servo.h"
#include <stdlib.h>
#include <string.h>

#define MAX_LUT_SIZE 181        // 서보모터 최대 가동 범위(0°~180°)
#define LUT_KNOT_STEP 5         // 5° 간격 압축 매듭 (5점 이동평균 대역폭 정합, SRAM/EEPROM 절감)
#define LUT_KNOT_COUNT 37       // 0°, 5°, ..., 180° 최대 37개 매듭
#define LUT_EEPROM_VERSION 5    // 5° 매듭 압축 LUT EEPROM 스키마 버전
#define LUT_MOTOR_MAGIC 0x4C55U // 'LU' 매직 헤더

// Arduino Uno 10-bit ADC (0~1023, 5.0V 기준)
#define ADC_MAX_INT 1023
#define MAX_ADC_VAL 1023.0f
#define DEFAULT_PRESSURE_MAX 400
#define MIN_VALID_PRESSURE_MAX 15 // FSR 캘리브레이션 최소 유효 최대치 (10-bit 환산)
#define DEFAULT_FLEX_PIN A0

// 한계점 탐색 및 소형 혼/와이어 유격 환경 정밀 판정 상수 (0.1 ADC = 1 deci-ADC, 10-bit 환산)
#define MIN_TOTAL_FLEX_SPAN_DECI 5   // 최소 유효 전체 변화폭: 0.5 ADC
#define EARLY_STOP_MIN_SPAN_DECI 150 // 조기 종료 허용 최소 누적 변화폭: 15.0 ADC
#define EARLY_STOP_WINDOW_DEG 20     // 연속 20°(10초) 정체 시 조기 종료
#define EARLY_STOP_FLAT_DECI 5       // 조기 종료 정체 허용 폭: 0.5 ADC
#define RELIABLE_STALL_SPAN_ADC 6    // 런타임 플렉스 기반 과부하(Stall) 감지를 활성화할 최소 순수 ADC 변화폭

// 한계점 탐색 스윕 속도 상수 (0.5초당 1° 탐색)
#define CALIB_SWEEP_STEP_MS 500
#define CALIB_START_SETTLE_MS 500

// 20kΩ 풀다운 분배회로 기준 플렉스 센서 정상 연결 ADC 유효 범위 (10-bit 환산)
#define FLEX_ADC_MIN_VALID 12
#define FLEX_ADC_MAX_VALID 1000

// main.cpp에 정의된 단일 공용 캘리브레이션 스크래치 버퍼 (스윕/FSR 측정 시 순차 재사용)
extern uint16_t g_calibScratch[MAX_LUT_SIZE];

__attribute__((noinline)) inline uint16_t crc16Update(uint16_t crc, const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    crc ^= ((uint16_t)data[i] << 8);
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000U) {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

struct MotorPersistBlock {
  uint16_t magic;
  uint8_t version;
  uint8_t motorId;
  uint8_t extendLimitAngle;
  uint8_t flexLimitAngle;
  uint8_t flags; // bit0: hasFlexZero, bit1: isCalibrated, bit2: isPressureCalibrated
  uint16_t lutSteps;
  uint16_t flexZeroAdc;
  uint16_t flexAdcExtend;
  uint16_t flexAdcFlex;
  uint16_t flexDeciExtend;
  uint16_t flexDeciFlex;
  uint16_t pressureMax;
  uint16_t fsrZeroOffset;
  uint8_t actualNormUp[LUT_KNOT_COUNT];
  uint8_t actualNormDown[LUT_KNOT_COUNT];
  uint8_t fsrNormUp[LUT_KNOT_COUNT];
  uint8_t fsrNormDown[LUT_KNOT_COUNT];
  uint16_t crc16;
};

class LutCalibrator {
public:
  uint8_t flexSensorPin;
  bool hasFlexZero;
  bool isCalibrated;
  bool isPressureCalibrated;
  MotorPersistBlock p;

  LutCalibrator(uint8_t pin = DEFAULT_FLEX_PIN, uint8_t id = 1)
      : flexSensorPin(pin),
        hasFlexZero(false),
        isCalibrated(false),
        isPressureCalibrated(false) {
    memset(&p, 0, sizeof(p));
    p.motorId = id;
    p.pressureMax = DEFAULT_PRESSURE_MAX;
  }

  void clearAllData() {
    uint8_t id = p.motorId;
    uint16_t fz = p.flexZeroAdc;
    bool hasFz = hasFlexZero;
    memset(&p, 0, sizeof(p));
    p.motorId = id;
    p.flexZeroAdc = fz;
    p.pressureMax = DEFAULT_PRESSURE_MAX;
    hasFlexZero = hasFz;
    isCalibrated = false;
    isPressureCalibrated = false;
  }

  bool isFullyReady() const {
    return isCalibrated && isPressureCalibrated && p.lutSteps >= 2;
  }

  void configure(uint8_t pin, uint8_t id) {
    flexSensorPin = pin;
    p.motorId = id;
  }

  uint8_t knotCount() const {
    if (p.flexLimitAngle == 0) {
      return 1;
    }
    uint8_t cnt = (uint8_t)((p.flexLimitAngle + LUT_KNOT_STEP - 1) / LUT_KNOT_STEP) + 1;
    return (cnt > LUT_KNOT_COUNT) ? LUT_KNOT_COUNT : cnt;
  }

  uint8_t knotAngle(uint8_t k) const {
    uint16_t ang = (uint16_t)k * LUT_KNOT_STEP;
    return (ang >= p.flexLimitAngle) ? p.flexLimitAngle : (uint8_t)ang;
  }

  static uint16_t adcToMillivolts(uint16_t adc) {
    return (uint16_t)(((uint32_t)adc * 5000UL + (ADC_MAX_INT / 2U)) / ADC_MAX_INT);
  }

  // 20kΩ 풀다운 전압 분배 저항 비례 역수 (1/ADC 비례 정수, float 제거)
  static uint32_t deciAdcToInvScaled(uint16_t deciAdc) {
    uint16_t minDeci = (uint16_t)FLEX_ADC_MIN_VALID * 10U;
    uint16_t maxDeci = (uint16_t)(ADC_MAX_INT - 1) * 10U;
    if (deciAdc < minDeci) deciAdc = minDeci;
    if (deciAdc > maxDeci) deciAdc = maxDeci;
    return 67108864UL / (uint32_t)deciAdc;
  }

  static uint8_t normRatioFromInv(uint32_t invCur, uint32_t invExt, uint32_t invFlx, uint8_t outScale) {
    int32_t span = (int32_t)invFlx - (int32_t)invExt;
    int32_t diff = (int32_t)invCur - (int32_t)invExt;
    if (span < 0) {
      span = -span;
      diff = -diff;
    }
    if (span == 0) return 0;
    if (diff <= 0) return 0;
    if (diff >= span) return outScale;
    return (uint8_t)(((uint32_t)diff * (uint32_t)outScale + (uint32_t)(span >> 1)) / (uint32_t)span);
  }

  /**
   * @brief 플렉스 센서 사분위 절사 평균(Interquartile Trimmed Mean) 0.1 ADC 정밀 읽기
   */
  __attribute__((noinline)) uint16_t readFlexDeciAdc(int samples = 32) const {
    if (samples < 16) samples = 16;
    if (samples > 64) samples = 64;

    (void)analogRead(flexSensorPin);

    uint16_t buf[64];
    for (int i = 0; i < samples; i++) {
      buf[i] = (uint16_t)analogRead(flexSensorPin);
    }
    for (int i = 1; i < samples; i++) {
      uint16_t key = buf[i];
      int j = i - 1;
      while (j >= 0 && buf[j] > key) {
        buf[j + 1] = buf[j];
        j--;
      }
      buf[j + 1] = key;
    }
    int trim = samples / 4;
    uint32_t sum = 0;
    uint32_t midCount = (uint32_t)(samples - 2 * trim);
    for (int i = trim; i < samples - trim; i++) {
      sum += buf[i];
    }
    return (uint16_t)((sum * 10UL + (midCount / 2UL)) / midCount);
  }

  uint16_t readFlexAdc() const {
    return (uint16_t)((readFlexDeciAdc(16) + 5U) / 10U);
  }

  bool isFlexSensorValid(uint16_t adc) const {
    return (adc >= FLEX_ADC_MIN_VALID && adc <= FLEX_ADC_MAX_VALID);
  }

  bool hasReliableStallFeedback() const {
    return isCalibrated && (abs((int)p.flexAdcFlex - (int)p.flexAdcExtend) >= RELIABLE_STALL_SPAN_ADC);
  }

  void setFlexZero(uint16_t adc) {
    p.flexZeroAdc = adc;
    hasFlexZero = isFlexSensorValid(adc);
    if (!isCalibrated) {
      p.flexAdcExtend = adc;
      p.flexDeciExtend = (uint16_t)(adc * 10U);
    }
  }

  void setPressureMax(uint16_t maxP) {
    p.pressureMax = (uint16_t)constrain((int)maxP, MIN_VALID_PRESSURE_MAX, ADC_MAX_INT);
  }

  static bool waitWithAbortCheck(unsigned long ms, bool (*onStepCheckAbort)()) {
    unsigned long start = millis();
    while (millis() - start < ms) {
      if (onStepCheckAbort && onStepCheckAbort()) {
        return true;
      }
      delay(5);
    }
    return (onStepCheckAbort && onStepCheckAbort());
  }

  __attribute__((noinline)) static void stepServoToZero(Servo &servo, int curAngle) {
    while (curAngle > 0) {
      curAngle = (curAngle > 20) ? (curAngle - 20) : 0;
      servo.write(curAngle);
      delay(80);
    }
    servo.write(0);
    delay(80);
  }

  __attribute__((noinline)) static void smoothDeciProfileInPlace(uint16_t *arr, int maxIdx) {
    if (maxIdx < 2) return;
    uint16_t origPrev2 = 0;
    uint16_t origPrev1 = 0;
    for (int a = 0; a <= maxIdx; a++) {
      uint16_t origCur = arr[a];
      int lo = max(0, a - 2);
      int hi = min(maxIdx, a + 2);
      uint32_t sum = 0;
      uint32_t cnt = 0;
      for (int k = lo; k <= hi; k++) {
        if (k == a - 2) {
          sum += origPrev2;
        } else if (k == a - 1) {
          sum += origPrev1;
        } else {
          sum += arr[k];
        }
        cnt++;
      }
      arr[a] = (uint16_t)((sum + cnt / 2U) / cnt);
      origPrev2 = origPrev1;
      origPrev1 = origCur;
    }
  }

  /**
   * @brief 0° -> 180°(최대각도) -> 0° 양방향 0.5초/1° 스윕 및 실제 손가락 각도 1:1 매듭 LUT 생성
   */
  __attribute__((noinline)) bool runBidirectionalFlexSweep(
      Servo &servo,
      bool (*onStepCheckAbort)() = nullptr,
      void (*onProgress)(uint8_t angle, bool isUp, uint8_t maxAng, int16_t deltaDeciAdc) = nullptr,
      const char **outErrP = nullptr) {
    memset(g_calibScratch, 0, sizeof(g_calibScratch));

    servo.write(0);
    if (onProgress) onProgress(0, true, 180, 0);
    if (waitWithAbortCheck(CALIB_START_SETTLE_MS, onStepCheckAbort)) {
      if (outErrP) *outErrP = PSTR("사용자 취소");
      return false;
    }

    uint16_t startDeci = readFlexDeciAdc(64);
    uint16_t startAdc = (uint16_t)((startDeci + 5U) / 10U);
    if (!isFlexSensorValid(startAdc)) {
      if (outErrP) *outErrP = PSTR("플렉스 센서 배선/범위 오류");
      return false;
    }
    g_calibScratch[0] = startDeci;

    int stoppedAngle = 180;
    for (int angle = 1; angle <= 180; angle++) {
      servo.write(angle);
      int16_t prevDelta = (int16_t)((int)g_calibScratch[angle - 1] - (int)startDeci);
      if (onProgress) onProgress((uint8_t)angle, true, 180, prevDelta);
      if (waitWithAbortCheck(CALIB_SWEEP_STEP_MS, onStepCheckAbort)) {
        stepServoToZero(servo, angle);
        if (outErrP) *outErrP = PSTR("상승 스윕 취소");
        return false;
      }

      uint16_t curDeci = readFlexDeciAdc(64);
      g_calibScratch[angle] = curDeci;
      int16_t curDelta = (int16_t)((int)curDeci - (int)startDeci);
      if (onProgress) onProgress((uint8_t)angle, true, 180, curDelta);

      if (angle >= 120 && abs((int)curDeci - (int)startDeci) >= EARLY_STOP_MIN_SPAN_DECI) {
        uint16_t winMin = g_calibScratch[angle - EARLY_STOP_WINDOW_DEG];
        uint16_t winMax = winMin;
        for (int k = angle - EARLY_STOP_WINDOW_DEG + 1; k <= angle; k++) {
          if (g_calibScratch[k] < winMin) winMin = g_calibScratch[k];
          if (g_calibScratch[k] > winMax) winMax = g_calibScratch[k];
        }
        if ((int)(winMax - winMin) <= EARLY_STOP_FLAT_DECI) {
          stoppedAngle = angle;
          break;
        }
      }
    }

    smoothDeciProfileInPlace(g_calibScratch, stoppedAngle);

    uint16_t baseDeci = g_calibScratch[0];
    uint16_t peakDeci = baseDeci;
    int maxAbsDelta = 0;
    for (int a = 1; a <= stoppedAngle; a++) {
      int d = abs((int)g_calibScratch[a] - (int)baseDeci);
      if (d > maxAbsDelta) {
        maxAbsDelta = d;
        peakDeci = g_calibScratch[a];
      }
    }

    if (maxAbsDelta < MIN_TOTAL_FLEX_SPAN_DECI) {
      stepServoToZero(servo, stoppedAngle);
      if (outErrP) *outErrP = PSTR("스윕 변화폭 부족(<0.5 ADC)");
      return false;
    }

    int tolDeci = max(2, maxAbsDelta / 35);
    int detectedMaxInt = stoppedAngle;
    if (abs((int)g_calibScratch[stoppedAngle] - (int)peakDeci) <= tolDeci * 2) {
      for (int a = stoppedAngle; a >= 10; a--) {
        if (abs((int)g_calibScratch[a] - (int)g_calibScratch[stoppedAngle]) <= tolDeci) {
          detectedMaxInt = a;
        } else {
          break;
        }
      }
    }
    if (detectedMaxInt < 10) detectedMaxInt = min(10, stoppedAngle);
    uint8_t detectedMax = (uint8_t)detectedMaxInt;

    uint16_t upDeciExt = g_calibScratch[0];
    uint16_t upDeciFlx = g_calibScratch[detectedMax];
    uint32_t invExtUp = deciAdcToInvScaled(upDeciExt);
    uint32_t invFlxUp = deciAdcToInvScaled(upDeciFlx);

    uint8_t kCnt = (detectedMax == 0)
                       ? 1
                       : (uint8_t)((detectedMax + LUT_KNOT_STEP - 1) / LUT_KNOT_STEP) + 1;
    if (kCnt > LUT_KNOT_COUNT) kCnt = LUT_KNOT_COUNT;

    uint8_t tmpNormUp[LUT_KNOT_COUNT];
    memset(tmpNormUp, 0, sizeof(tmpNormUp));
    for (uint8_t k = 0; k < kCnt; k++) {
      uint16_t rawAng = (uint16_t)k * LUT_KNOT_STEP;
      uint8_t ang = (rawAng >= detectedMax) ? detectedMax : (uint8_t)rawAng;
      if (invExtUp == invFlxUp) {
        tmpNormUp[k] = (uint8_t)(((uint16_t)ang * 255U + (detectedMax / 2U)) / detectedMax);
      } else {
        tmpNormUp[k] = normRatioFromInv(deciAdcToInvScaled(g_calibScratch[ang]), invExtUp, invFlxUp, 255);
      }
      if (k > 0 && tmpNormUp[k] < tmpNormUp[k - 1]) {
        tmpNormUp[k] = tmpNormUp[k - 1];
      }
    }

    // 2단계: 정지 각도 -> 0° 하강 스윕 (동일 스크래치 버퍼 재사용)
    uint16_t prevDownDeci = startDeci;
    for (int angle = stoppedAngle; angle >= 0; angle--) {
      if (angle < stoppedAngle) {
        servo.write(angle);
        int16_t curDelta = (angle < (int)detectedMax) ? (int16_t)((int)prevDownDeci - (int)startDeci) : 0;
        if (onProgress) onProgress((uint8_t)min(angle, (int)detectedMax), false, detectedMax, curDelta);
        if (waitWithAbortCheck(CALIB_SWEEP_STEP_MS, onStepCheckAbort)) {
          stepServoToZero(servo, angle);
          if (outErrP) *outErrP = PSTR("하강 스윕 취소");
          return false;
        }
      }
      if (angle <= (int)detectedMax) {
        uint16_t curDeci = readFlexDeciAdc(64);
        g_calibScratch[angle] = curDeci;
        prevDownDeci = curDeci;
        if (onProgress) {
          onProgress((uint8_t)angle, false, detectedMax, (int16_t)((int)curDeci - (int)startDeci));
        }
      }
    }
    smoothDeciProfileInPlace(g_calibScratch, detectedMax);

    servo.write(0);
    p.extendLimitAngle = 0;
    p.flexLimitAngle = detectedMax;
    p.lutSteps = (uint16_t)detectedMax + 1;
    p.flexDeciExtend = upDeciExt;
    p.flexDeciFlex = upDeciFlx;
    p.flexAdcExtend = (uint16_t)((upDeciExt + 5U) / 10U);
    p.flexAdcFlex = (uint16_t)((upDeciFlx + 5U) / 10U);
    p.flexZeroAdc = p.flexAdcExtend;
    hasFlexZero = true;

    memcpy(p.actualNormUp, tmpNormUp, sizeof(p.actualNormUp));

    uint32_t invExtDn = deciAdcToInvScaled(g_calibScratch[0]);
    uint32_t invFlxDn = deciAdcToInvScaled(g_calibScratch[detectedMax]);
    bool fallbackToUp = (invExtDn == invFlxDn);

    memset(p.actualNormDown, 0, sizeof(p.actualNormDown));
    for (uint8_t k = 0; k < kCnt; k++) {
      uint8_t ang = knotAngle(k);
      if (fallbackToUp) {
        if (invExtUp == invFlxUp) {
          p.actualNormDown[k] = (uint8_t)(((uint16_t)ang * 255U + (detectedMax / 2U)) / detectedMax);
        } else {
          p.actualNormDown[k] = tmpNormUp[k];
        }
      } else {
        p.actualNormDown[k] = normRatioFromInv(deciAdcToInvScaled(g_calibScratch[ang]), invExtDn, invFlxDn, 255);
      }
      if (k > 0 && p.actualNormDown[k] < p.actualNormDown[k - 1]) {
        p.actualNormDown[k] = p.actualNormDown[k - 1];
      }
    }

    isCalibrated = true;
    isPressureCalibrated = false;
    memset(p.fsrNormUp, 0, sizeof(p.fsrNormUp));
    memset(p.fsrNormDown, 0, sizeof(p.fsrNormDown));
    return true;
  }

  /**
   * @brief 등간격 FSR 측정 데이터(t=0 ~ t=t_0)로부터 1:1:1 압축 LUT 생성 (순수 정수 연산)
   */
  __attribute__((noinline)) bool buildFsrLutFromUniformSeries(
      const uint16_t *samples,
      int count,
      uint16_t stepMs,
      const char **outErrP = nullptr) {
    if (!isCalibrated || p.lutSteps < 2) {
      if (outErrP) *outErrP = PSTR("모터 한계 탐색 먼저 필요");
      return false;
    }
    if (samples == nullptr || count < 5 || stepMs == 0) {
      if (outErrP) *outErrP = PSTR("FSR 샘플 수 부족");
      return false;
    }

    uint32_t t0 = (uint32_t)(count - 1) * (uint32_t)stepMs;
    uint16_t peakVal = samples[count - 1];
    if (t0 < 100UL || peakVal < MIN_VALID_PRESSURE_MAX) {
      if (outErrP) *outErrP = PSTR("FSR 최대 압력/시간 부족");
      return false;
    }

    uint8_t kCnt = knotCount();
    uint16_t tmpFsr[LUT_KNOT_COUNT];
    uint8_t tmpNormUp[LUT_KNOT_COUNT];
    memset(tmpNormUp, 0, sizeof(tmpNormUp));

    if (!extractAndFilterFsrList(p.actualNormUp, kCnt, samples, count, peakVal, tmpFsr, outErrP)) {
      return false;
    }
    for (uint8_t k = 0; k < kCnt; k++) {
      tmpNormUp[k] = (uint8_t)(((uint32_t)tmpFsr[k] * 255UL + (peakVal / 2U)) / peakVal);
    }
    tmpNormUp[0] = 0;
    tmpNormUp[kCnt - 1] = 255;

    if (!extractAndFilterFsrList(p.actualNormDown, kCnt, samples, count, peakVal, tmpFsr, outErrP)) {
      return false;
    }
    memset(p.fsrNormDown, 0, sizeof(p.fsrNormDown));
    for (uint8_t k = 0; k < kCnt; k++) {
      p.fsrNormDown[k] = (uint8_t)(((uint32_t)tmpFsr[k] * 255UL + (peakVal / 2U)) / peakVal);
    }
    p.fsrNormDown[0] = 0;
    p.fsrNormDown[kCnt - 1] = 255;

    memcpy(p.fsrNormUp, tmpNormUp, sizeof(p.fsrNormUp));
    setPressureMax(peakVal);
    isPressureCalibrated = true;
    return true;
  }

  __attribute__((noinline)) uint8_t mapPressureToServoAngle(uint16_t pressure, bool flexing) const {
    if (!isFullyReady() || pressure == 0) return 0;
    if (pressure >= p.pressureMax) return p.flexLimitAngle;

    uint8_t kCnt = knotCount();
    if (kCnt < 2) return 0;
    const uint8_t *lut = flexing ? p.fsrNormUp : p.fsrNormDown;

    uint16_t pNorm = (uint16_t)(((uint32_t)pressure * 255UL + (p.pressureMax / 2U)) / p.pressureMax);
    if (pNorm > 255U) pNorm = 255U;
    if ((uint8_t)pNorm <= lut[0]) return 0;
    if ((uint8_t)pNorm >= lut[kCnt - 1]) return p.flexLimitAngle;

    uint8_t low = 1;
    uint8_t high = (uint8_t)(kCnt - 1);
    while (low < high) {
      uint8_t mid = (uint8_t)((low + high) >> 1);
      if (lut[mid] >= (uint8_t)pNorm) {
        high = mid;
      } else {
        low = (uint8_t)(mid + 1);
      }
    }
    uint8_t hi = low;
    uint8_t lo = (uint8_t)(hi - 1);
    uint8_t angHi = knotAngle(hi);
    if (lut[hi] <= lut[lo]) {
      return angHi;
    }
    uint8_t angLo = knotAngle(lo);
    uint16_t dLut = (uint16_t)(lut[hi] - lut[lo]);
    uint16_t num = (uint16_t)(pNorm - lut[lo]) * (uint16_t)(angHi - angLo);
    uint8_t deg = (uint8_t)(angLo + (uint8_t)((num + (dLut >> 1)) / dLut));
    return (deg > p.flexLimitAngle) ? p.flexLimitAngle : deg;
  }

  __attribute__((noinline)) uint8_t getTargetFingerAngle(uint8_t servoDeg, bool flexing) const {
    if (!isCalibrated || p.lutSteps < 2) return 0;
    if (servoDeg >= p.flexLimitAngle) servoDeg = p.flexLimitAngle;
    uint8_t kCnt = knotCount();
    const uint8_t *lut = flexing ? p.actualNormUp : p.actualNormDown;
    uint8_t lo = servoDeg / LUT_KNOT_STEP;
    uint8_t norm;
    if (lo >= kCnt - 1) {
      norm = lut[kCnt - 1];
    } else {
      uint8_t angLo = knotAngle(lo);
      uint8_t angHi = knotAngle((uint8_t)(lo + 1));
      uint8_t span = (uint8_t)(angHi - angLo);
      if (span == 0) {
        norm = lut[lo];
      } else {
        uint8_t d = (uint8_t)(servoDeg - angLo);
        norm = (uint8_t)(((uint16_t)lut[lo] * (span - d) + (uint16_t)lut[lo + 1] * d + (span >> 1)) / span);
      }
    }
    return (uint8_t)(((uint16_t)norm * p.flexLimitAngle + 127U) / 255U);
  }

  __attribute__((noinline)) uint16_t getFsrValueAtServoAngle(uint8_t servoDeg, bool flexing) const {
    if (!isFullyReady()) return 0;
    if (servoDeg >= p.flexLimitAngle) return p.pressureMax;
    uint8_t kCnt = knotCount();
    const uint8_t *lut = flexing ? p.fsrNormUp : p.fsrNormDown;
    uint8_t lo = servoDeg / LUT_KNOT_STEP;
    uint8_t norm;
    if (lo >= kCnt - 1) {
      norm = lut[kCnt - 1];
    } else {
      uint8_t angLo = knotAngle(lo);
      uint8_t angHi = knotAngle((uint8_t)(lo + 1));
      uint8_t span = (uint8_t)(angHi - angLo);
      if (span == 0) {
        norm = lut[lo];
      } else {
        uint8_t d = (uint8_t)(servoDeg - angLo);
        norm = (uint8_t)(((uint16_t)lut[lo] * (span - d) + (uint16_t)lut[lo + 1] * d + (span >> 1)) / span);
      }
    }
    return (uint16_t)(((uint32_t)norm * p.pressureMax + 127UL) / 255UL);
  }

  __attribute__((noinline)) uint8_t readCurrentFingerAngleFromDeci(uint16_t flexDeciAdc) const {
    uint16_t adc = (uint16_t)((flexDeciAdc + 5U) / 10U);
    if (!isCalibrated || p.lutSteps < 2 || !isFlexSensorValid(adc)) return 0;
    uint32_t invExt = deciAdcToInvScaled(p.flexDeciExtend);
    uint32_t invFlx = deciAdcToInvScaled(p.flexDeciFlex);
    if (invExt == invFlx) return 0;
    uint32_t invCur = deciAdcToInvScaled(flexDeciAdc);
    return normRatioFromInv(invCur, invExt, invFlx, p.flexLimitAngle);
  }

  uint8_t readCurrentFingerAngle(uint16_t flexAdc) const {
    return readCurrentFingerAngleFromDeci((uint16_t)(flexAdc * 10U));
  }

  __attribute__((noinline)) void saveToEeprom(uint16_t baseAddr, uint16_t fsrZero) {
    p.magic = LUT_MOTOR_MAGIC;
    p.version = LUT_EEPROM_VERSION;
    p.flags = (uint8_t)((hasFlexZero ? 1U : 0U) |
                        (isCalibrated ? 2U : 0U) |
                        (isPressureCalibrated ? 4U : 0U));
    p.fsrZeroOffset = fsrZero;
    p.crc16 = crc16Update(0xFFFFU, (const uint8_t *)&p, sizeof(p) - sizeof(p.crc16));
    eeprom_update_block(&p, (void *)(uintptr_t)baseAddr, sizeof(p));
  }

  __attribute__((noinline)) bool loadFromEeprom(uint16_t baseAddr, uint16_t &outFsrZero) {
    uint8_t savedId = p.motorId;
    clearAllData();
    eeprom_read_block(&p, (const void *)(uintptr_t)baseAddr, sizeof(p));

    uint16_t calcCrc = crc16Update(0xFFFFU, (const uint8_t *)&p, sizeof(p) - sizeof(p.crc16));
    if (p.magic != LUT_MOTOR_MAGIC || p.version != LUT_EEPROM_VERSION ||
        p.motorId != savedId || p.crc16 != calcCrc) {
      p.motorId = savedId;
      clearAllData();
      return false;
    }

    hasFlexZero = (p.flags & 1U) != 0;
    isCalibrated = (p.flags & 2U) != 0;
    isPressureCalibrated = (p.flags & 4U) != 0;
    p.extendLimitAngle = 0;
    if (p.pressureMax < MIN_VALID_PRESSURE_MAX || p.pressureMax > ADC_MAX_INT) {
      p.pressureMax = DEFAULT_PRESSURE_MAX;
    }
    outFsrZero = p.fsrZeroOffset;

    if (p.flexLimitAngle > 180 || p.flexLimitAngle < 5 || !isCalibrated) {
      clearAllData();
      return false;
    }
    p.lutSteps = (uint16_t)p.flexLimitAngle + 1;
    return isFullyReady();
  }

  // [UNO 전환: 기존 ESP32 Preferences NVS 메서드 비활성화]
  // void saveToNvs(Preferences &prefs) const { ... }
  // bool loadFromNvs(Preferences &prefs) { ... }

private:
  static uint16_t interpolateAtUniformRatio(
      const uint16_t *samples, int count, uint8_t num, uint8_t den) {
    if (num == 0 || den == 0) return samples[0];
    if (num >= den) return samples[count - 1];
    uint32_t scaledIdx = ((uint32_t)num * (uint32_t)(count - 1) * 256UL) / (uint32_t)den;
    int lo = (int)(scaledIdx >> 8);
    if (lo >= count - 1) return samples[count - 1];
    uint8_t frac = (uint8_t)(scaledIdx & 0xFFU);
    uint32_t blended = (uint32_t)samples[lo] * (256U - frac) + (uint32_t)samples[lo + 1] * frac;
    return (uint16_t)((blended + 128UL) >> 8);
  }

  __attribute__((noinline)) bool extractAndFilterFsrList(
      const uint8_t *actualNorm,
      uint8_t kCnt,
      const uint16_t *samples,
      int count,
      uint16_t peakVal,
      uint16_t *outFsr,
      const char **outErrP) const {
    uint8_t minNorm = actualNorm[0];
    uint8_t maxNorm = actualNorm[0];
    for (uint8_t k = 1; k < kCnt; k++) {
      if (actualNorm[k] < minNorm) minNorm = actualNorm[k];
      if (actualNorm[k] > maxNorm) maxNorm = actualNorm[k];
    }

    uint8_t spanNorm = (uint8_t)(maxNorm - minNorm);
    for (uint8_t k = 0; k < kCnt; k++) {
      uint8_t num = (spanNorm > 0) ? (uint8_t)(actualNorm[k] - minNorm) : k;
      uint8_t den = (spanNorm > 0) ? spanNorm : (uint8_t)(kCnt - 1);
      outFsr[k] = interpolateAtUniformRatio(samples, count, num, den);
    }

    uint16_t excessiveThresh = (uint16_t)(((uint32_t)peakVal * 15UL) / 100UL);
    if (excessiveThresh < 10U) excessiveThresh = 10U;

    uint16_t runningMax = outFsr[0];
    for (uint8_t k = 1; k < kCnt; k++) {
      if (outFsr[k] > runningMax) {
        runningMax = outFsr[k];
      } else {
        uint16_t drop = runningMax - outFsr[k];
        if (drop > excessiveThresh) {
          bool isSingleSpike = (k >= 2 && outFsr[k - 1] == runningMax &&
                                ((int)outFsr[k - 2] - (int)outFsr[k]) <= (int)excessiveThresh);
          if (!isSingleSpike) {
            if (outErrP) *outErrP = PSTR("FSR 과도 감소(재측정 필요)");
            return false;
          }
        }
      }
    }

    for (int pass = 0; pass < 12; pass++) {
      bool changed = false;
      for (uint8_t k = 1; k < kCnt; k++) {
        if (outFsr[k] < outFsr[k - 1]) {
          int devPrev = -1;
          int devCur = -1;
          if (k >= 2) {
            devPrev = abs((int)outFsr[k - 1] * 2 - ((int)outFsr[k - 2] + (int)outFsr[k]));
          }
          if (k + 1 < kCnt) {
            devCur = abs((int)outFsr[k] * 2 - ((int)outFsr[k - 1] + (int)outFsr[k + 1]));
          }

          if (devPrev >= devCur && k >= 2) {
            outFsr[k - 1] = (uint16_t)(((uint32_t)outFsr[k - 2] + (uint32_t)outFsr[k]) / 2U);
            changed = true;
          } else if (k + 1 < kCnt) {
            outFsr[k] = (uint16_t)(((uint32_t)outFsr[k - 1] + (uint32_t)outFsr[k + 1]) / 2U);
            changed = true;
          }
        }
      }
      if (!changed) break;
    }

    outFsr[0] = 0;
    for (uint8_t k = 1; k < kCnt; k++) {
      if (outFsr[k] < outFsr[k - 1]) {
        outFsr[k] = outFsr[k - 1];
      }
    }
    outFsr[kCnt - 1] = peakVal;
    return true;
  }
};

#endif // LUT_CALIBRATOR_H
