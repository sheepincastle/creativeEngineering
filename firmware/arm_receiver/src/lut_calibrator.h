/**
 * @file lut_calibrator.h
 * @brief 가변 단계(flexLimit - extendLimit + 1) 비선형 보정 룩업 테이블(LUT) 관리 및
 *        플렉스 센서(2.2인치, 20kΩ 분배회로) 기반 양끝 한계 탐색 / 선형 역매핑 보정 엔진 (다중 모터/센서 채널 지원)
 */

#ifndef LUT_CALIBRATOR_H
#define LUT_CALIBRATOR_H

#include <Arduino.h>
#include <Preferences.h>
#include <ESP32Servo.h>
#include <math.h>
#include <stdio.h>

#define MAX_LUT_SIZE 181            // 서보모터 최대 가동 범위(0°~180°)를 수용하는 배열 최대 크기
#define MAX_ADC_VAL 4095.0f
#define LEGACY_PRESSURE_LUT_SIZE 33 // 구형 NVS 33점 압력곡선 호환 마이그레이션용 크기
#define DEFAULT_PRESSURE_MAX 1500   // 기본 FSR 유효 최대 압력 상한 (영점 보정 후 기본 최대 ADC 1500)
#define MIN_VALID_PRESSURE_MAX 100  // 사용자 최대 압력 캘리브레이션 최소 유효값
#define DEFAULT_FLEX_PIN 35     // 기본 플렉스 센서 핀 (1번 플렉스 센서: GPIO 35)

// 한계점 탐색 시 누적 변화량 기반 기구적 끝점 도달 판정 상수
// (2.2인치 플렉스 + 20kΩ 풀다운 실측 변화폭 ~450~466 ADC 기준, 1°당 약 2.5 ADC 변화 -> 15 ADC 이상 변화 시 정상 이동으로 판정)
#define FLEX_MOVE_MIN_DELTA 15  // 기준점 대비 이 값 이상 ADC가 변하면 손가락이 계속 움직이는 것으로 판정
#define LIMIT_STALL_STEPS 12    // 서보가 12° 이상 회전하는 동안 누적 ADC 변화가 없으면 기구적 한계 도달로 확정

// 한계점 탐색 스윕 속도 상수 (30ms당 1° 탐색)
#define CALIB_SWEEP_STEP_MS     30   // 1° 스윕당 대기 시간 (ms)
#define CALIB_INITIAL_SETTLE_MS 500  // 시작 중앙각(90°) 이동 후 정착 대기 시간 (ms)
#define CALIB_LIMIT_SETTLE_MS   300  // 신전 한계각 정착 대기 시간 (ms)

// 20kΩ 풀다운 분배회로 기준 플렉스 센서 정상 연결 ADC 유효 범위 (단선 < 50, 쇼트 > 4000)
#define FLEX_ADC_MIN_VALID 50
#define FLEX_ADC_MAX_VALID 4000

// 2.2인치 플렉스 센서 + 20kΩ 풀다운 실측 기본 ADC (채널별 개체차 반영)
#define DEFAULT_FLEX1_ADC_EXTEND 880
#define DEFAULT_FLEX1_ADC_FLEX   414
#define DEFAULT_FLEX2_ADC_EXTEND 890
#define DEFAULT_FLEX2_ADC_FLEX   440

class LutCalibrator {
public:
    uint8_t  flexSensorPin;          // 할당된 플렉스 센서 ADC1 핀 번호 (예: 35, 34)
    uint8_t  motorId;                // 모터 식별 번호 (1: 1·2번 마디용, 2: 3번 마디용)
    char     nvsPrefix[6];           // NVS 키 충돌 방지용 접두사 (예: "m1_", "m2_")

    uint8_t  angleLut[MAX_LUT_SIZE]; // 각 단계에 대응하는 서보 목표 각도 (extendLimit ~ flexLimit)
    uint16_t lutSteps;               // 실제 활성화된 LUT 단계 수 = (flexLimitAngle - extendLimitAngle + 1)
    bool     isCalibrated;           // 플렉스 센서 실측 캘리브레이션 완료 여부

    // 플렉스 센서 양끝단 ADC 값, 서보 한계 각도 및 사용자 압력 선형화 곡선
    uint16_t flexAdcExtend;     // 신전 한계각에서의 플렉스 센서 ADC 값
    uint16_t flexAdcFlex;       // 굴곡 한계각에서의 플렉스 센서 ADC 값
    uint8_t  extendLimitAngle;  // 1단계에서 찾은 실제 신전 한계각 (기본 0도)
    uint8_t  flexLimitAngle;    // 1단계에서 찾은 실제 굴곡 한계각 (기본 180도)
    uint16_t pressureMax;       // 사용자별 FSR 최대 압력 실측값 (0 ~ pressureMax 구간을 LUT 전체에 매핑)
    uint16_t pressureCurve[MAX_LUT_SIZE];      // 서보 LUT(lutSteps)와 동일 크기의 실측 FSR 압력 선형화 커브
    uint16_t pressureLutSteps;                 // pressureCurve의 활성 단계 수 (항상 lutSteps와 동기화)
    bool     isPressureCalibrated;             // 5초 연속 램프 압력 곡선 보정 완료 여부
    uint16_t flexLut[MAX_LUT_SIZE];            // 서보 LUT(lutSteps)와 동일 크기의 플렉스 기준 ADC 테이블
    bool     hasFlexBase;                      // 플렉스 기본상태(0°) 기준점 실측/저장 여부
    uint16_t flexProfileAdc[MAX_LUT_SIZE];     // 한계각 탐색 시 서보 각도별 실측 플렉스 ADC 프로파일
    bool     hasFlexProfile;                   // 각도별 실측 플렉스 프로파일 보유 여부

    LutCalibrator(uint8_t pin = DEFAULT_FLEX_PIN, const char *prefix = "m1_", uint8_t id = 1)
        : flexSensorPin(pin),
          motorId(id),
          lutSteps(181),
          isCalibrated(false),
          flexAdcExtend((id == 2) ? DEFAULT_FLEX2_ADC_EXTEND : DEFAULT_FLEX1_ADC_EXTEND),
          flexAdcFlex((id == 2) ? DEFAULT_FLEX2_ADC_FLEX : DEFAULT_FLEX1_ADC_FLEX),
          extendLimitAngle(0),
          flexLimitAngle(180),
          pressureMax(DEFAULT_PRESSURE_MAX),
          pressureLutSteps(181),
          isPressureCalibrated(false),
          hasFlexBase(false),
          hasFlexProfile(false) {
        snprintf(nvsPrefix, sizeof(nvsPrefix), "%s", prefix);
        for (int i = 0; i < MAX_LUT_SIZE; i++) {
            flexProfileAdc[i] = 0;
            flexLut[i] = 0;
        }
        resetPressureCurve();
        generateArccosLut(true);
    }

    /**
     * @brief 압력 선형화 곡선을 서보 LUT(lutSteps) 크기의 기본 선형(0 ~ DEFAULT_PRESSURE_MAX) 상태로 초기화
     */
    void resetPressureCurve() {
        isPressureCalibrated = false;
        pressureMax = DEFAULT_PRESSURE_MAX;
        pressureLutSteps = (lutSteps >= 2 && lutSteps <= MAX_LUT_SIZE) ? lutSteps : MAX_LUT_SIZE;
        for (uint16_t i = 0; i < pressureLutSteps; i++) {
            pressureCurve[i] = (uint16_t)round(((float)i / (float)(pressureLutSteps - 1)) * (float)DEFAULT_PRESSURE_MAX);
        }
    }

    /**
     * @brief 사용자 맞춤형 FSR 최대 압력 상한 설정 (MIN_VALID_PRESSURE_MAX ~ 4095)
     */
    void setPressureMax(uint16_t maxP) {
        pressureMax = (uint16_t)constrain((int)maxP, MIN_VALID_PRESSURE_MAX, 4095);
    }

    uint16_t getDefaultFlexAdcExtend() const {
        return (motorId == 2) ? DEFAULT_FLEX2_ADC_EXTEND : DEFAULT_FLEX1_ADC_EXTEND;
    }

    uint16_t getDefaultFlexAdcFlex() const {
        return (motorId == 2) ? DEFAULT_FLEX2_ADC_FLEX : DEFAULT_FLEX1_ADC_FLEX;
    }

    /**
     * @brief ADC 원시값을 ESP32 3.3V 기준 전압(V)으로 변환
     */
    static float adcToVoltage(uint16_t adc) {
        return ((float)adc / MAX_ADC_VAL) * 3.3f;
    }

    /**
     * @brief 채널별 플렉스 센서 핀 번호 및 NVS 키 접두사 설정
     */
    void configure(uint8_t pin, const char *prefix, uint8_t id) {
        flexSensorPin = pin;
        motorId = id;
        snprintf(nvsPrefix, sizeof(nvsPrefix), "%s", prefix);
        if (!isCalibrated && !hasFlexBase) {
            flexAdcExtend = getDefaultFlexAdcExtend();
            flexAdcFlex = getDefaultFlexAdcFlex();
            rebuildFlexLut();
        }
    }

    /**
     * @brief 플렉스 센서 ADC 평균 읽기 (노이즈 억제용 16회 평균)
     */
    uint16_t readFlexAdc() {
        uint32_t sum = 0;
        for (int i = 0; i < 16; i++) {
            sum += analogRead(flexSensorPin);
        }
        return (uint16_t)(sum / 16);
    }

    /**
     * @brief 플렉스 센서 하드웨어 연결 및 기준 ADC 유효성 확인
     * @details 보정 여부(isCalibrated)와 분리하여, arccos 기본 LUT 상태에서도
     *          센서가 정상 연결되어 있으면 폐루프 각도 피드백이 유지되도록 판별함.
     */
    bool isFlexSensorValid(uint16_t adc) const {
        return (adc >= FLEX_ADC_MIN_VALID && adc <= FLEX_ADC_MAX_VALID &&
                abs((int)flexAdcExtend - (int)flexAdcFlex) >= 30);
    }

    bool isFlexSensorValid() {
        return isFlexSensorValid(readFlexAdc());
    }

    /**
     * @brief 20kΩ 풀다운 전압 분배 회로의 플렉스 ADC 값을 저항 비례값(R_flex / R_pull)으로 역산
     * @details V_adc = Vcc * R_pull / (R_flex + R_pull) -> R_flex / R_pull = (4095 / ADC) - 1
     *          분배 회로의 반비례 비선형 왜곡을 제거해 굽힘 각도에 가까운 선형 척도로 변환함
     */
    static float adcToFlexResistanceRatio(uint16_t adc) {
        float safeAdc = (adc < FLEX_ADC_MIN_VALID) ? (float)FLEX_ADC_MIN_VALID : (float)adc;
        if (safeAdc > 4094.0f) safeAdc = 4094.0f;
        return (MAX_ADC_VAL / safeAdc) - 1.0f;
    }

    /**
     * @brief 서보 LUT(lutSteps)와 동일 크기의 플렉스 기준 테이블(flexLut) 재구축
     */
    void rebuildFlexLut() {
        lutSteps = (uint16_t)constrain((int)flexLimitAngle - (int)extendLimitAngle + 1, 2, MAX_LUT_SIZE);
        if (hasFlexProfile && isCalibrated) {
            for (uint16_t i = 0; i < lutSteps; i++) {
                flexLut[i] = flexProfileAdc[extendLimitAngle + i];
            }
            return;
        }

        float rExt = adcToFlexResistanceRatio(flexAdcExtend);
        float rFlx = adcToFlexResistanceRatio(flexAdcFlex);
        bool adcDec = (flexAdcFlex <= flexAdcExtend);
        for (uint16_t i = 0; i < lutSteps; i++) {
            float u = (float)i / (float)(lutSteps - 1);
            float targetR = rExt + u * (rFlx - rExt);
            int adcVal = (int)round(MAX_ADC_VAL / (targetR + 1.0f));
            flexLut[i] = (uint16_t)constrain(adcVal, FLEX_ADC_MIN_VALID, FLEX_ADC_MAX_VALID);
        }
        flexLut[0] = (uint16_t)constrain((int)flexAdcExtend, FLEX_ADC_MIN_VALID, FLEX_ADC_MAX_VALID);
        flexLut[lutSteps - 1] = (uint16_t)constrain((int)flexAdcFlex, FLEX_ADC_MIN_VALID, FLEX_ADC_MAX_VALID);
        for (uint16_t i = 1; i < lutSteps; i++) {
            if (adcDec) {
                if (flexLut[i] > flexLut[i - 1]) flexLut[i] = flexLut[i - 1];
            } else {
                if (flexLut[i] < flexLut[i - 1]) flexLut[i] = flexLut[i - 1];
            }
        }
    }

    /**
     * @brief 압력 선형화 곡선(pressureCurve)의 단계 수를 서보 LUT 크기(newSteps = lutSteps)로 리샘플링 동기화
     */
    void resamplePressureCurve(uint16_t newSteps) {
        newSteps = (uint16_t)constrain((int)newSteps, 2, MAX_LUT_SIZE);
        if (pressureLutSteps == newSteps) return;

        if (!isPressureCalibrated || pressureLutSteps < 2) {
            for (uint16_t j = 0; j < newSteps; j++) {
                pressureCurve[j] = (uint16_t)round(((float)j / (float)(newSteps - 1)) * (float)pressureMax);
            }
            pressureLutSteps = newSteps;
            return;
        }

        uint16_t tmp[MAX_LUT_SIZE];
        uint16_t oldSteps = pressureLutSteps;
        uint16_t peakVal = pressureCurve[oldSteps - 1];
        for (uint16_t j = 0; j < newSteps; j++) {
            if (j == 0) {
                tmp[j] = 0;
            } else if (j == newSteps - 1) {
                tmp[j] = peakVal;
            } else {
                float pos = ((float)j / (float)(newSteps - 1)) * (float)(oldSteps - 1);
                int lo = (int)floorf(pos);
                int hi = min((int)oldSteps - 1, lo + 1);
                float frac = pos - (float)lo;
                float val = (1.0f - frac) * (float)pressureCurve[lo] + frac * (float)pressureCurve[hi];
                tmp[j] = (uint16_t)constrain((int)round(val), 0, 4095);
            }
        }
        for (uint16_t j = 0; j < newSteps; j++) {
            pressureCurve[j] = tmp[j];
            if (j > 0 && pressureCurve[j] < pressureCurve[j - 1]) {
                pressureCurve[j] = pressureCurve[j - 1];
            }
        }
        pressureCurve[newSteps - 1] = peakVal;
        pressureLutSteps = newSteps;
    }

    /**
     * @brief 실측 flexProfileAdc로부터 lutSteps 크기의 angleLut 재계산
     */
    void rebuildAngleLutFromProfile() {
        lutSteps = (uint16_t)constrain((int)flexLimitAngle - (int)extendLimitAngle + 1, 2, MAX_LUT_SIZE);
        float rExt = adcToFlexResistanceRatio(flexAdcExtend);
        float rFlx = adcToFlexResistanceRatio(flexAdcFlex);
        bool rIncreasing = (rFlx >= rExt);

        for (uint16_t i = 0; i < lutSteps; i++) {
            if (i == 0) {
                angleLut[i] = extendLimitAngle;
                continue;
            }
            if (i == lutSteps - 1) {
                angleLut[i] = flexLimitAngle;
                continue;
            }
            float targetRatio = (float)i / (float)(lutSteps - 1);
            float targetR = rExt + targetRatio * (rFlx - rExt);

            uint8_t bestServoAngle = flexLimitAngle;
            for (int a = extendLimitAngle + 1; a <= flexLimitAngle; a++) {
                float rPrev = adcToFlexResistanceRatio(flexProfileAdc[a - 1]);
                float rNow = adcToFlexResistanceRatio(flexProfileAdc[a]);
                if (rIncreasing ? (rNow >= targetR) : (rNow <= targetR)) {
                    if (fabsf(rNow - rPrev) < 1e-5f) {
                        bestServoAngle = (uint8_t)a;
                    } else {
                        float frac = constrain((targetR - rPrev) / (rNow - rPrev), 0.0f, 1.0f);
                        bestServoAngle = (uint8_t)constrain((int)round((float)(a - 1) + frac),
                                                            extendLimitAngle, flexLimitAngle);
                    }
                    break;
                }
            }
            angleLut[i] = bestServoAngle;
        }
    }

    /**
     * @brief 플렉스 센서 기본상태(0°) 전압/ADC 기준점 업데이트 및 LUT 재정렬
     */
    bool updateFlexBaseline(uint16_t measuredBaseAdc) {
        if (measuredBaseAdc < FLEX_ADC_MIN_VALID || measuredBaseAdc > FLEX_ADC_MAX_VALID) {
            return false;
        }
        if (!isCalibrated) {
            if ((int)measuredBaseAdc < (int)flexAdcFlex + 80) {
                return false;
            }
        } else {
            bool adcDec = (flexAdcFlex <= flexAdcExtend);
            if (adcDec ? ((int)measuredBaseAdc < (int)flexAdcFlex + 60)
                       : ((int)flexAdcFlex < (int)measuredBaseAdc + 60)) {
                return false;
            }
        }

        if (hasFlexProfile && isCalibrated && (flexLimitAngle > extendLimitAngle)) {
            bool adcDecreasing = (flexAdcFlex <= measuredBaseAdc);
            int delta = (int)measuredBaseAdc - (int)flexProfileAdc[extendLimitAngle];
            for (int a = extendLimitAngle; a <= flexLimitAngle; a++) {
                float t = (float)(a - extendLimitAngle) / (float)(flexLimitAngle - extendLimitAngle);
                int v = (int)round((float)flexProfileAdc[a] + (1.0f - t) * (float)delta);
                flexProfileAdc[a] = (uint16_t)constrain(v, FLEX_ADC_MIN_VALID, FLEX_ADC_MAX_VALID);
            }
            flexProfileAdc[extendLimitAngle] = measuredBaseAdc;
            flexProfileAdc[flexLimitAngle] = flexAdcFlex;
            for (int a = extendLimitAngle + 1; a <= flexLimitAngle; a++) {
                if (adcDecreasing) {
                    if (flexProfileAdc[a] > flexProfileAdc[a - 1]) flexProfileAdc[a] = flexProfileAdc[a - 1];
                } else {
                    if (flexProfileAdc[a] < flexProfileAdc[a - 1]) flexProfileAdc[a] = flexProfileAdc[a - 1];
                }
            }
            flexAdcExtend = measuredBaseAdc;
            hasFlexBase = true;
            rebuildAngleLutFromProfile();
        } else {
            flexAdcExtend = measuredBaseAdc;
            hasFlexBase = true;
        }

        rebuildFlexLut();
        return true;
    }

    /**
     * @brief 측정된 플렉스 ADC 값을 통해 현재 실제 서보모터 등가 각도(extendLimitAngle ~ flexLimitAngle)를 산출
     */
    uint8_t readCurrentServoAngle(uint16_t adc) {
        if (abs((int)flexAdcExtend - (int)flexAdcFlex) < 30) return extendLimitAngle;

        float rCur = adcToFlexResistanceRatio(adc);
        float rExt = adcToFlexResistanceRatio(flexAdcExtend);
        float rFlx = adcToFlexResistanceRatio(flexAdcFlex);
        if (fabsf(rFlx - rExt) < 1e-4f) return extendLimitAngle;
        bool rIncreasing = (rFlx >= rExt);

        // 실측된 각도별 플렉스 저항 프로파일이 있으면 프로파일 기반 역보간으로 서보 등가 각도를 정밀 산출
        if (hasFlexProfile && isCalibrated && (flexLimitAngle > extendLimitAngle)) {
            float rStart = adcToFlexResistanceRatio(flexProfileAdc[extendLimitAngle]);
            float rEnd = adcToFlexResistanceRatio(flexProfileAdc[flexLimitAngle]);
            if (rIncreasing) {
                if (rCur <= rStart) return extendLimitAngle;
                if (rCur >= rEnd) return flexLimitAngle;
            } else {
                if (rCur >= rStart) return extendLimitAngle;
                if (rCur <= rEnd) return flexLimitAngle;
            }

            for (int a = extendLimitAngle + 1; a <= flexLimitAngle; a++) {
                float rPrev = adcToFlexResistanceRatio(flexProfileAdc[a - 1]);
                float rNow = adcToFlexResistanceRatio(flexProfileAdc[a]);
                if (rIncreasing ? (rNow >= rCur) : (rNow <= rCur)) {
                    if (fabsf(rNow - rPrev) < 1e-5f) return (uint8_t)a;
                    float frac = constrain((rCur - rPrev) / (rNow - rPrev), 0.0f, 1.0f);
                    return (uint8_t)constrain((int)round((float)(a - 1) + frac), extendLimitAngle, flexLimitAngle);
                }
            }
            return flexLimitAngle;
        }

        // 미보정/arccos 상태: 서보 LUT(lutSteps)와 동일 크기의 flexLut 이진 탐색으로 오차 없이 매핑
        uint16_t steps = (lutSteps >= 2 && lutSteps <= MAX_LUT_SIZE) ? lutSteps : MAX_LUT_SIZE;
        bool adcDecreasing = (flexLut[steps - 1] <= flexLut[0]);
        if (adcDecreasing) {
            if (adc >= flexLut[0]) return angleLut[0];
            if (adc <= flexLut[steps - 1]) return angleLut[steps - 1];
        } else {
            if (adc <= flexLut[0]) return angleLut[0];
            if (adc >= flexLut[steps - 1]) return angleLut[steps - 1];
        }

        int low = 0;
        int high = (int)steps - 1;
        while (low + 1 < high) {
            int mid = low + (high - low) / 2;
            bool afterOrAtMid = adcDecreasing ? (adc <= flexLut[mid]) : (adc >= flexLut[mid]);
            if (afterOrAtMid) {
                low = mid;
            } else {
                high = mid;
            }
        }
        float rLo = adcToFlexResistanceRatio(flexLut[low]);
        float rHi = adcToFlexResistanceRatio(flexLut[low + 1]);
        float segFrac = (fabsf(rHi - rLo) < 1e-5f) ? 0.0f : constrain((rCur - rLo) / (rHi - rLo), 0.0f, 1.0f);
        float deg = (1.0f - segFrac) * (float)angleLut[low] + segFrac * (float)angleLut[low + 1];
        return (uint8_t)constrain((int)round(deg), extendLimitAngle, flexLimitAngle);
    }

    uint8_t readCurrentServoAngle() {
        return readCurrentServoAngle(readFlexAdc());
    }

    /**
     * @brief 캘리브레이션 미실시 기본값: (flexLimit - extendLimit + 1) 단계의 arccos LUT 생성
     */
    void generateArccosLut(bool resetEndpoints = true) {
        lutSteps = (uint16_t)(flexLimitAngle - extendLimitAngle + 1);
        if (lutSteps < 2) lutSteps = 2;
        if (lutSteps > MAX_LUT_SIZE) lutSteps = MAX_LUT_SIZE;

        for (uint16_t i = 0; i < lutSteps; i++) {
            float u = (float)i / (float)(lutSteps - 1); // 0.0 ~ 1.0 (가변 N단계)
            float acosInput = 1.0f - (2.0f * u);        // 1.0 ~ -1.0

            if (acosInput > 1.0f) acosInput = 1.0f;
            if (acosInput < -1.0f) acosInput = -1.0f;

            float normalizedAngle = acosf(acosInput) / M_PI; // 0.0 ~ 1.0
            float deg = extendLimitAngle + normalizedAngle * (float)(flexLimitAngle - extendLimitAngle);
            angleLut[i] = (uint8_t)constrain((int)round(deg), extendLimitAngle, flexLimitAngle);
        }
        isCalibrated = false;
        hasFlexProfile = false;
        if (resetEndpoints) {
            flexAdcExtend = getDefaultFlexAdcExtend();
            flexAdcFlex = getDefaultFlexAdcFlex();
            hasFlexBase = false;
        }
        rebuildFlexLut();
        resamplePressureCurve(lutSteps);
        Serial.printf("[LUT #%u] %u단계(%u°~%u°) 역코사인(arccos) 기본 LUT 생성 완료\n",
                      motorId, lutSteps, extendLimitAngle, flexLimitAngle);
    }

    /**
     * @brief 캘리브레이션 대기 중 비상 정지/텔레메트리 콜백 주기적 확인
     * @return true면 중단 요청(Abort), false면 정상 진행
     */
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

    /**
     * @brief 서보모터 왕복 스윕을 통한 양끝 한계 지점 탐색 및 (flexLimit - extendLimit + 1) 단계 선형 LUT 생성
     * @details 1. 서보모터를 신전 방향과 굴곡 방향으로 움직여 누적 플렉스 ADC 변화가 멈추는 실제 기구적 한계점을 찾음
     *          2. 신전 한계각 ~ 굴곡 한계각 사이의 모든 정수 각도 개수(lutSteps)만큼 LUT 단계를 설정하고,
     *             압력 패킷에 따라 플렉스 센서가 선형으로 변하도록 서보 각도를 역매핑함
     *          3. 스윕 도중 onStepCheckAbort()가 true를 반환하면 기존 한계각/LUT를 보존한 채 즉시 중단함
     * @return true: 스윕 정상 완료(미감지 시 arccos 복원 포함), false: 일시정지/비상정지 요청으로 중단됨
     */
    bool runFullFlexCalibration(Servo &servo, bool (*onStepCheckAbort)() = nullptr) {
        Serial.printf("[CALIB #%u (GPIO %u)] 플렉스 센서 기반 양끝 한계 탐색 및 선형화 캘리브레이션 시작...\n",
                      motorId, flexSensorPin);

        uint16_t sweepAdc[MAX_LUT_SIZE] = {0};

        // 0. 중간 각도(90도)에서 출발
        servo.write(90);
        if (waitWithAbortCheck(CALIB_INITIAL_SETTLE_MS, onStepCheckAbort)) {
            Serial.printf("[CALIB #%u] 중단 요청 감지 -> 기존 보정 데이터를 유지하고 스윕을 취소합니다.\n", motorId);
            return false;
        }

        // 1-A. 신전 한계각 탐색 (90도 -> 0도 방향 스윕)
        uint16_t anchorAdc = readFlexAdc();
        uint8_t lastMovingAngle = 90;
        int stallSteps = 0;

        for (int angle = 90; angle >= 0; angle--) {
            servo.write(angle);
            if (waitWithAbortCheck(CALIB_SWEEP_STEP_MS, onStepCheckAbort)) {
                Serial.printf("[CALIB #%u] 신전 탐색 중 중단 요청 감지 -> 스윕 취소\n", motorId);
                return false;
            }
            uint16_t curAdc = readFlexAdc();

            if (abs((int)curAdc - (int)anchorAdc) >= FLEX_MOVE_MIN_DELTA) {
                // 손가락이 정상적으로 계속 펴지고 있음 -> 기준점 갱신
                anchorAdc = curAdc;
                lastMovingAngle = (uint8_t)angle;
                stallSteps = 0;
            } else if (angle < 90 - 15) {
                // 초기 와이어 유격 구간(15도) 통과 후 LIMIT_STALL_STEPS(12도) 동안 변화가 없으면 신전 한계로 확정
                stallSteps++;
                if (stallSteps >= LIMIT_STALL_STEPS) {
                    break;
                }
            }
        }
        uint8_t newExtendLimit = lastMovingAngle;
        servo.write(newExtendLimit);
        if (waitWithAbortCheck(CALIB_LIMIT_SETTLE_MS, onStepCheckAbort)) {
            Serial.printf("[CALIB #%u] 신전 한계 정착 중 중단 요청 감지 -> 스윕 취소\n", motorId);
            return false;
        }
        uint16_t newAdcExtend = readFlexAdc();

        // 1-B. 굴곡 한계각 탐색 및 각도별 플렉스 응답 측정 (newExtendLimit -> 180도 스윕)
        anchorAdc = newAdcExtend;
        lastMovingAngle = newExtendLimit;
        stallSteps = 0;

        for (int angle = newExtendLimit; angle <= 180; angle++) {
            servo.write(angle);
            if (waitWithAbortCheck(CALIB_SWEEP_STEP_MS, onStepCheckAbort)) {
                Serial.printf("[CALIB #%u] 굴곡 탐색 중 중단 요청 감지 -> 스윕 취소\n", motorId);
                return false;
            }
            uint16_t curAdc = readFlexAdc();
            sweepAdc[angle] = curAdc;

            if (abs((int)curAdc - (int)anchorAdc) >= FLEX_MOVE_MIN_DELTA) {
                // 손가락이 정상적으로 계속 굽혀지고 있음 -> 기준점 갱신
                anchorAdc = curAdc;
                lastMovingAngle = (uint8_t)angle;
                stallSteps = 0;
            } else if (angle > newExtendLimit + 20) {
                stallSteps++;
                if (stallSteps >= LIMIT_STALL_STEPS) {
                    break;
                }
            }
        }
        uint8_t newFlexLimit = lastMovingAngle;
        if (newFlexLimit <= newExtendLimit + 15) {
            // 센서가 미연결되었거나 변화가 감지되지 않은 경우 안전 기본 범위(0~180도) 복원
            extendLimitAngle = 0;
            flexLimitAngle = 180;
            generateArccosLut(!hasFlexBase);
            servo.write(extendLimitAngle);
            Serial.printf("[CALIB #%u] 플렉스 센서 변화가 감지되지 않아 기본 arccos LUT(0°~180°)를 유지합니다.\n", motorId);
            return true;
        }
        uint16_t newAdcFlex = sweepAdc[newFlexLimit];

        // 모든 스윕이 정상 완료된 시점에만 멤버 변수 커밋
        extendLimitAngle = newExtendLimit;
        flexLimitAngle = newFlexLimit;
        flexAdcExtend = newAdcExtend;
        flexAdcFlex = newAdcFlex;

        // 각도별 실측 플렉스 ADC 프로파일 구축 (3점 평활화 + 단조성 보정)
        bool adcDecreasing = (newAdcFlex <= newAdcExtend);
        flexProfileAdc[extendLimitAngle] = newAdcExtend;
        flexProfileAdc[flexLimitAngle] = newAdcFlex;
        for (int a = extendLimitAngle + 1; a < flexLimitAngle; a++) {
            uint32_t avg = (uint32_t)sweepAdc[a - 1] + (uint32_t)sweepAdc[a] + (uint32_t)sweepAdc[a + 1];
            flexProfileAdc[a] = (uint16_t)(avg / 3U);
        }
        for (int a = extendLimitAngle + 1; a <= flexLimitAngle; a++) {
            if (adcDecreasing) {
                if (flexProfileAdc[a] > flexProfileAdc[a - 1]) {
                    flexProfileAdc[a] = flexProfileAdc[a - 1];
                }
            } else {
                if (flexProfileAdc[a] < flexProfileAdc[a - 1]) {
                    flexProfileAdc[a] = flexProfileAdc[a - 1];
                }
            }
        }
        flexAdcExtend = flexProfileAdc[extendLimitAngle];
        flexAdcFlex = flexProfileAdc[flexLimitAngle];
        hasFlexBase = true;
        hasFlexProfile = true;

        // 2. 신전 한계각 ~ 굴곡 한계각 사이의 모든 정수 각도 수(lutSteps)로 LUT 크기 설정
        // 3. 저항 역산 선형화 비율(0~100% 굽힘)에 대응하는 서보모터 각도를 프로파일 역보간으로 1:1 매칭
        rebuildAngleLutFromProfile();

        // 캘리브레이션 종료 후 신전 한계각 위치로 복귀
        servo.write(extendLimitAngle);
        isCalibrated = true;
        rebuildFlexLut();
        resamplePressureCurve(lutSteps);

        Serial.printf("[CALIB #%u] 완료! 신전 한계각=%u°(ADC:%u), 굴곡 한계각=%u°(ADC:%u) -> 저항 역산 실측 프로파일 + %u단계 통합 LUT 생성\n",
                      motorId, extendLimitAngle, flexAdcExtend, flexLimitAngle, flexAdcFlex, lutSteps);
        return true;
    }

    /**
     * @brief 5초 연속 램프(0% -> 100% 일정 속도 가압) 샘플로부터 서보 LUT(lutSteps)와 동일 크기의 압력 선형화 LUT 생성
     * @details 가압 시작 전 무부하 구간을 트리밍하고, 시작점~최고점 구간을 (lutSteps - 1)등분해 단조 비감소 압력 커브를 구축
     */
    bool buildPressureCurveFromRamp(const uint16_t *samples, int count) {
        if (samples == nullptr || count < 10) return false;

        uint16_t peakVal = 0;
        int peakIdx = 0;
        for (int i = 0; i < count; i++) {
            if (samples[i] >= peakVal) {
                peakVal = samples[i];
                peakIdx = i;
            }
        }
        if (peakVal < MIN_VALID_PRESSURE_MAX) return false;

        int startThresh = max(15, (int)((float)peakVal * 0.03f));
        int startIdx = 0;
        for (int k = 0; k <= peakIdx; k++) {
            if ((int)samples[k] >= startThresh) {
                startIdx = (k > 0) ? (k - 1) : 0;
                break;
            }
        }
        if (peakIdx - startIdx < 10) {
            startIdx = 0;
        }
        int span = peakIdx - startIdx;
        if (span < 1) return false;

        uint16_t targetSteps = (lutSteps >= 2 && lutSteps <= MAX_LUT_SIZE) ? lutSteps : MAX_LUT_SIZE;
        for (uint16_t j = 0; j < targetSteps; j++) {
            if (j == 0) {
                pressureCurve[j] = 0;
                continue;
            }
            if (j == targetSteps - 1) {
                pressureCurve[j] = peakVal;
                continue;
            }
            float pos = (float)startIdx + ((float)j / (float)(targetSteps - 1)) * (float)span;
            int idx0 = constrain((int)floorf(pos), startIdx, peakIdx);
            int idx1 = min(peakIdx, idx0 + 1);
            float frac = pos - (float)idx0;
            float interp = (1.0f - frac) * (float)samples[idx0] + frac * (float)samples[idx1];
            int prevIdx = max(startIdx, idx0 - 1);
            int nextIdx = min(peakIdx, idx1 + 1);
            float smoothed = 0.5f * interp + 0.25f * (float)samples[prevIdx] + 0.25f * (float)samples[nextIdx];
            pressureCurve[j] = (uint16_t)constrain((int)round(smoothed), 0, 4095);
        }

        // 단조 비감소 보장 (역매핑 시 구간 역전 방지)
        for (uint16_t j = 1; j < targetSteps; j++) {
            if (pressureCurve[j] < pressureCurve[j - 1]) {
                pressureCurve[j] = pressureCurve[j - 1];
            }
        }
        pressureCurve[targetSteps - 1] = peakVal;
        pressureLutSteps = targetSteps;

        setPressureMax(peakVal);
        isPressureCalibrated = true;
        return true;
    }

    /**
     * @brief 실시간 FSR 압력에 대응하는 LUT 인덱스 위치(0.0 ~ lutSteps - 1)를 이진 탐색으로 산출
     */
    float findPressureStepPosition(uint16_t pressure) const {
        uint16_t maxP = (pressureMax >= MIN_VALID_PRESSURE_MAX) ? pressureMax : DEFAULT_PRESSURE_MAX;
        uint16_t steps = (lutSteps >= 2 && lutSteps <= MAX_LUT_SIZE) ? lutSteps : MAX_LUT_SIZE;
        if (pressure == 0) return 0.0f;
        if (pressure >= maxP) return (float)(steps - 1);

        if (!isPressureCalibrated || pressureLutSteps != steps || pressureCurve[steps - 1] < MIN_VALID_PRESSURE_MAX) {
            return constrain(((float)pressure / (float)maxP) * (float)(steps - 1), 0.0f, (float)(steps - 1));
        }

        float curveMax = (float)pressureCurve[steps - 1];
        float effP = ((float)pressure * curveMax) / (float)maxP;
        if (effP <= (float)pressureCurve[0]) return 0.0f;
        if (effP >= curveMax) return (float)(steps - 1);

        int low = 1;
        int high = (int)steps - 1;
        while (low < high) {
            int mid = low + (high - low) / 2;
            if ((float)pressureCurve[mid] >= effP) {
                high = mid;
            } else {
                low = mid + 1;
            }
        }
        int hi = low;
        int lo = hi - 1;
        if (pressureCurve[hi] <= pressureCurve[lo]) {
            return (float)hi;
        }
        float segFrac = (effP - (float)pressureCurve[lo]) /
                        (float)(pressureCurve[hi] - pressureCurve[lo]);
        return (float)lo + constrain(segFrac, 0.0f, 1.0f);
    }

    /**
     * @brief 실시간 FSR 압력을 체감 압력 비율(0.0 ~ 1.0)로 역매핑 (FSR 비선형성 제거)
     */
    float mapPressureToRatio(uint16_t pressure) const {
        uint16_t steps = (lutSteps >= 2 && lutSteps <= MAX_LUT_SIZE) ? lutSteps : MAX_LUT_SIZE;
        return findPressureStepPosition(pressure) / (float)max(1, (int)steps - 1);
    }

    /**
     * @brief 체감 굽힘 비율 u(0.0 ~ 1.0)에 1:1 대응하는 목표 서보 각도 산출
     */
    uint8_t mapRatioToAngle(float u) const {
        if (u <= 0.0f) return angleLut[0];
        if (u >= 1.0f) return angleLut[lutSteps - 1];

        // 체감 압력 비율 u(0.0 ~ 1.0)를 0 ~ (lutSteps - 1) 인덱스로 매핑 및 보간
        float normalized = u * (float)(lutSteps - 1);
        int idx = (int)normalized;
        float frac = normalized - idx;

        if (idx >= (int)lutSteps - 1) return angleLut[lutSteps - 1];

        float angle = (1.0f - frac) * angleLut[idx] + frac * angleLut[idx + 1];
        return (uint8_t)constrain((int)round(angle), extendLimitAngle, flexLimitAngle);
    }

    /**
     * @brief 입력 압력값(0 ~ pressureMax)을 압력 선형화 역매핑 + 동일 크기(lutSteps) 서보 LUT로 1:1 직접 변환
     */
    uint8_t mapPressureToAngle(uint16_t pressure) {
        float stepPos = findPressureStepPosition(pressure);
        int idx = (int)stepPos;
        float frac = stepPos - (float)idx;
        if (idx >= (int)lutSteps - 1) return angleLut[lutSteps - 1];
        float angle = (1.0f - frac) * (float)angleLut[idx] + frac * (float)angleLut[idx + 1];
        return (uint8_t)constrain((int)round(angle), extendLimitAngle, flexLimitAngle);
    }

    /**
     * @brief NVS(비휘발성 메모리)에 채널별 통합 LUT(angleLut, flexLut, pressureCurve), 한계 지점 및 기준점 저장
     */
    void saveToNvs(Preferences &prefs) {
        char key[16];
        snprintf(key, sizeof(key), "%slut_tbl", nvsPrefix);
        prefs.putBytes(key, angleLut, sizeof(angleLut));

        snprintf(key, sizeof(key), "%slut_stp", nvsPrefix);
        prefs.putUShort(key, lutSteps);

        snprintf(key, sizeof(key), "%sext_lim", nvsPrefix);
        prefs.putUChar(key, extendLimitAngle);

        snprintf(key, sizeof(key), "%sflx_lim", nvsPrefix);
        prefs.putUChar(key, flexLimitAngle);

        snprintf(key, sizeof(key), "%sadc_ext", nvsPrefix);
        prefs.putUShort(key, flexAdcExtend);

        snprintf(key, sizeof(key), "%sadc_flx", nvsPrefix);
        prefs.putUShort(key, flexAdcFlex);

        snprintf(key, sizeof(key), "%sfz_cal", nvsPrefix);
        prefs.putBool(key, hasFlexBase);

        snprintf(key, sizeof(key), "%sis_cal", nvsPrefix);
        prefs.putBool(key, isCalibrated);

        snprintf(key, sizeof(key), "%sflx_lut", nvsPrefix);
        prefs.putBytes(key, flexLut, sizeof(flexLut));

        snprintf(key, sizeof(key), "%sflx_pf", nvsPrefix);
        prefs.putBytes(key, flexProfileAdc, sizeof(flexProfileAdc));

        snprintf(key, sizeof(key), "%shas_pf", nvsPrefix);
        prefs.putBool(key, hasFlexProfile);

        snprintf(key, sizeof(key), "%sp_max", nvsPrefix);
        prefs.putUShort(key, pressureMax);

        snprintf(key, sizeof(key), "%sp_stp", nvsPrefix);
        prefs.putUShort(key, pressureLutSteps);

        snprintf(key, sizeof(key), "%sp_lut", nvsPrefix);
        prefs.putBytes(key, pressureCurve, sizeof(pressureCurve));

        snprintf(key, sizeof(key), "%sp_cal", nvsPrefix);
        prefs.putBool(key, isPressureCalibrated);

        Serial.printf("[NVS #%u] %u단계 통합 LUT(서보·플렉스·압력), 기본점(%u), 압력곡선(%s, max=%u) 저장 완료\n",
                      motorId, lutSteps, flexAdcExtend,
                      isPressureCalibrated ? "보정" : "선형", pressureMax);
    }

    /**
     * @brief NVS에서 저장된 채널별 통합 LUT, 플렉스 기준점 및 압력 선형화 곡선 로드 (구형 33점 압력곡선 자동 업그레이드 포함)
     * @return true: 실제 플렉스 보정 완료 데이터가 유효하게 로드됨, false: 미보정 또는 저장 데이터 없음
     */
    bool loadFromNvs(Preferences &prefs) {
        char key[16];
        snprintf(key, sizeof(key), "%sfz_cal", nvsPrefix);
        hasFlexBase = prefs.getBool(key, false);

        char keyTbl[16];
        snprintf(keyTbl, sizeof(keyTbl), "%slut_tbl", nvsPrefix);
        bool hasTbl = (prefs.isKey(keyTbl) && prefs.getBytesLength(keyTbl) == sizeof(angleLut));

        if (hasTbl) {
            prefs.getBytes(keyTbl, angleLut, sizeof(angleLut));

            snprintf(key, sizeof(key), "%sext_lim", nvsPrefix);
            extendLimitAngle = prefs.getUChar(key, 0);

            snprintf(key, sizeof(key), "%sflx_lim", nvsPrefix);
            flexLimitAngle = prefs.getUChar(key, 180);

            // 한계각 역전 및 최대 각도(180도) 초과 방어
            if (flexLimitAngle > 180) flexLimitAngle = 180;
            if (extendLimitAngle >= flexLimitAngle) {
                extendLimitAngle = 0;
                flexLimitAngle = 180;
            }

            // lutSteps를 (flexLimitAngle - extendLimitAngle + 1) 및 [2, MAX_LUT_SIZE] 범위로 강제 정규화
            lutSteps = (uint16_t)(flexLimitAngle - extendLimitAngle + 1);
            if (lutSteps < 2) lutSteps = 2;
            if (lutSteps > MAX_LUT_SIZE) lutSteps = MAX_LUT_SIZE;

            snprintf(key, sizeof(key), "%sadc_ext", nvsPrefix);
            flexAdcExtend = prefs.getUShort(key, getDefaultFlexAdcExtend());

            snprintf(key, sizeof(key), "%sadc_flx", nvsPrefix);
            flexAdcFlex = prefs.getUShort(key, getDefaultFlexAdcFlex());

            snprintf(key, sizeof(key), "%sis_cal", nvsPrefix);
            isCalibrated = prefs.getBool(key, false);

            hasFlexProfile = false;
            char keyPf[16];
            snprintf(keyPf, sizeof(keyPf), "%sflx_pf", nvsPrefix);
            snprintf(key, sizeof(key), "%shas_pf", nvsPrefix);
            bool loadedHasPf = prefs.getBool(key, false);
            if (isCalibrated && loadedHasPf && prefs.isKey(keyPf) &&
                prefs.getBytesLength(keyPf) == sizeof(flexProfileAdc)) {
                prefs.getBytes(keyPf, flexProfileAdc, sizeof(flexProfileAdc));
                bool pfValid = true;
                for (int a = extendLimitAngle; a <= flexLimitAngle; a++) {
                    if (flexProfileAdc[a] < FLEX_ADC_MIN_VALID || flexProfileAdc[a] > FLEX_ADC_MAX_VALID) {
                        pfValid = false;
                        break;
                    }
                }
                if (pfValid && abs((int)flexProfileAdc[extendLimitAngle] - (int)flexProfileAdc[flexLimitAngle]) >= 30) {
                    bool adcDec = (flexProfileAdc[flexLimitAngle] <= flexProfileAdc[extendLimitAngle]);
                    for (int a = extendLimitAngle + 1; a <= flexLimitAngle; a++) {
                        if (adcDec) {
                            if (flexProfileAdc[a] > flexProfileAdc[a - 1]) flexProfileAdc[a] = flexProfileAdc[a - 1];
                        } else {
                            if (flexProfileAdc[a] < flexProfileAdc[a - 1]) flexProfileAdc[a] = flexProfileAdc[a - 1];
                        }
                    }
                    hasFlexProfile = true;
                }
            }

            // 로드된 LUT 테이블 값의 안전 범위 클램핑
            for (uint16_t i = 0; i < lutSteps; i++) {
                if (angleLut[i] < extendLimitAngle) angleLut[i] = extendLimitAngle;
                if (angleLut[i] > flexLimitAngle) angleLut[i] = flexLimitAngle;
            }

            if (!isCalibrated) {
                generateArccosLut(!hasFlexBase);
            }
        } else if (hasFlexBase) {
            snprintf(key, sizeof(key), "%sadc_ext", nvsPrefix);
            uint16_t savedBase = prefs.getUShort(key, getDefaultFlexAdcExtend());
            if (savedBase >= FLEX_ADC_MIN_VALID && savedBase <= FLEX_ADC_MAX_VALID) {
                flexAdcExtend = savedBase;
            } else {
                hasFlexBase = false;
            }
        }

        // 압력 상한 및 pressureCurve 로드 (신규 lutSteps 크기 또는 구형 33점 NVS 호환)
        snprintf(key, sizeof(key), "%sp_max", nvsPrefix);
        uint16_t loadedMaxP = prefs.getUShort(key, DEFAULT_PRESSURE_MAX);
        setPressureMax(loadedMaxP);

        char keyPLut[16];
        snprintf(keyPLut, sizeof(keyPLut), "%sp_lut", nvsPrefix);
        snprintf(key, sizeof(key), "%sp_cal", nvsPrefix);
        bool loadedPCal = prefs.getBool(key, false);
        size_t pLen = prefs.isKey(keyPLut) ? prefs.getBytesLength(keyPLut) : 0;

        if (loadedPCal && pLen == sizeof(pressureCurve)) {
            prefs.getBytes(keyPLut, pressureCurve, sizeof(pressureCurve));
            snprintf(key, sizeof(key), "%sp_stp", nvsPrefix);
            uint16_t loadedPSteps = prefs.getUShort(key, lutSteps);
            pressureLutSteps = (uint16_t)constrain((int)loadedPSteps, 2, MAX_LUT_SIZE);
            pressureCurve[0] = 0;
            for (uint16_t j = 1; j < pressureLutSteps; j++) {
                if (pressureCurve[j] > 4095) pressureCurve[j] = 4095;
                if (pressureCurve[j] < pressureCurve[j - 1]) {
                    pressureCurve[j] = pressureCurve[j - 1];
                }
            }
            isPressureCalibrated = (pressureCurve[pressureLutSteps - 1] >= MIN_VALID_PRESSURE_MAX);
        } else if (loadedPCal && pLen == LEGACY_PRESSURE_LUT_SIZE * sizeof(uint16_t)) {
            uint16_t legacyCurve[LEGACY_PRESSURE_LUT_SIZE];
            prefs.getBytes(keyPLut, legacyCurve, sizeof(legacyCurve));
            pressureCurve[0] = 0;
            for (int j = 1; j < LEGACY_PRESSURE_LUT_SIZE; j++) {
                uint16_t v = (legacyCurve[j] > 4095) ? 4095 : legacyCurve[j];
                if (v < pressureCurve[j - 1]) v = pressureCurve[j - 1];
                pressureCurve[j] = v;
            }
            pressureLutSteps = LEGACY_PRESSURE_LUT_SIZE;
            isPressureCalibrated = (pressureCurve[LEGACY_PRESSURE_LUT_SIZE - 1] >= MIN_VALID_PRESSURE_MAX);
        } else {
            isPressureCalibrated = false;
        }

        if (!isPressureCalibrated && pressureMax == 4095) {
            resetPressureCurve();
        }
        if (!isPressureCalibrated) {
            pressureLutSteps = 0; // 강제로 lutSteps 크기의 선형 압력 테이블 재구축
        }
        resamplePressureCurve(lutSteps);
        rebuildFlexLut();

        if (hasTbl) {
            Serial.printf("[NVS #%u] 저장된 %u단계(%u°~%u°) 통합 LUT, 프로파일(%s), 압력(%u단계 %s, max=%u) 로드 완료 (플렉스=%s)\n",
                          motorId, lutSteps, extendLimitAngle, flexLimitAngle,
                          hasFlexProfile ? "실측" : "미보유",
                          pressureLutSteps, isPressureCalibrated ? "보정" : "선형", pressureMax,
                          isCalibrated ? "성공" : "미보정");
            return isCalibrated;
        }
        Serial.printf("[NVS #%u] 저장된 LUT가 없어 %u단계 arccos 기본값을 사용합니다 (압력=%u단계 %s, max=%u).\n",
                      motorId, lutSteps, pressureLutSteps,
                      isPressureCalibrated ? "보정" : "선형", pressureMax);
        return false;
    }
};

#endif // LUT_CALIBRATOR_H
