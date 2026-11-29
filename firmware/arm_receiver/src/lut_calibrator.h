/**
 * @file lut_calibrator.h
 * @brief 양방향(0->180° / 180->0°) 와이어 유격 보상 플렉스-서보-FSR 1:1:1 LUT 엔진
 * @details 1. 아크코사인(arccos) 기본 LUT를 완전히 제거하고 반드시 캘리브레이션 완료 후 구동
 *          2. 0.5초당 1도씩 0°->180°(한계각) 상승 스윕 및 한계각->0° 하강 스윕으로 양방향 플렉스 프로파일 수집
 *          3. 실제 손가락 각도 정규화 비율을 t_0에 곱해 FSR 1:1:1 LUT 구축 (과도 감소 시 재측정, 미세 감소 스파이크 평균 대체)
 *          4. NVS에 양방향 1:1:1 LUT 즉시 영구 저장 및 로드
 */

#ifndef LUT_CALIBRATOR_H
#define LUT_CALIBRATOR_H

#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MAX_LUT_SIZE 181           // 서보모터 최대 가동 범위(0°~180°)
#define LUT_NVS_VERSION 3          // 양방향 1:1:1 LUT 스키마 버전 (0.1 ADC 단위 정밀 프로파일)
#define MAX_ADC_VAL 4095.0f
#define DEFAULT_PRESSURE_MAX 1500
#define MIN_VALID_PRESSURE_MAX 60  // FSR 캘리브레이션 최소 유효 최대치
#define DEFAULT_FLEX_PIN 35

// 한계점 탐색 및 소형 혼/와이어 유격 환경 정밀 판정 상수 (0.1 ADC = 1 deci-ADC)
#define MIN_TOTAL_FLEX_SPAN_DECI 15   // 최소 유효 전체 변화폭: 1.5 ADC (15 deci-ADC)
#define EARLY_STOP_MIN_SPAN_DECI 600  // 조기 종료를 허용할 최소 누적 변화폭: 60.0 ADC (충분히 큰 가동폭에서만 조기 정지 허용)
#define EARLY_STOP_WINDOW_DEG 20      // 연속 20°(10초) 동안 변화가 1.5 ADC 미만일 때만 조기 한계 도달로 판정
#define EARLY_STOP_FLAT_DECI 15       // 조기 종료 정체 판정 허용 폭: 1.5 ADC
#define RELIABLE_STALL_SPAN_ADC 25    // 런타임 플렉스 기반 과부하(Stall) 감지를 활성화할 최소 순수 ADC 변화폭

// 한계점 탐색 스윕 속도 상수 (0.5초당 1° 탐색)
#define CALIB_SWEEP_STEP_MS 500
#define CALIB_START_SETTLE_MS 500

// 20kΩ 풀다운 분배회로 기준 플렉스 센서 정상 연결 ADC 유효 범위
#define FLEX_ADC_MIN_VALID 50
#define FLEX_ADC_MAX_VALID 4000

// FSR 리스트 검증 상수 (최대치 대비 15% 초과 감소 시 과도한 감소로 판정 -> 재측정)
#define FSR_EXCESSIVE_DROP_RATIO 0.15f

class LutCalibrator {
public:
    uint8_t flexSensorPin;
    uint8_t motorId;
    char nvsPrefix[6];

    // 가동 범위 (항상 0° ~ flexLimitAngle)
    uint8_t extendLimitAngle;
    uint8_t flexLimitAngle;
    uint16_t lutSteps; // flexLimitAngle + 1

    // 캘리브레이션 완료 플래그
    bool hasFlexZero;
    bool isCalibrated;         // 0->max->0 모터 한계 탐색 및 실제 각도 LUT 완료
    bool isPressureCalibrated; // FSR 1:1:1 LUT 완료

    // 플렉스 센서 기준점
    uint16_t flexZeroAdc;   // 0° 영점 저장 시 측정된 ADC
    uint16_t flexAdcExtend; // 0° 실측 ADC
    uint16_t flexAdcFlex;   // 최대각도 실측 ADC

    // 양방향 서보각(0..flexLimitAngle) <-> 플렉스(0.1 ADC) <-> 실제 손가락 각도(0.1° 단위) <-> FSR(1:1:1)
    uint16_t flexProfileUp[MAX_LUT_SIZE];   // 0° -> max 갈 때 서보 각도별 플렉스 (0.1 ADC = 0..40950)
    uint16_t flexProfileDown[MAX_LUT_SIZE]; // max -> 0° 갈 때 서보 각도별 플렉스 (0.1 ADC = 0..40950)
    uint16_t actualAngleUp[MAX_LUT_SIZE];   // 0° -> max 실제 손가락 각도 (0.1° 단위, 0~1800)
    uint16_t actualAngleDown[MAX_LUT_SIZE]; // max -> 0° 실제 손가락 각도 (0.1° 단위, 0~1800)
    uint16_t fsrLutUp[MAX_LUT_SIZE];        // 0° -> max 1:1:1 매칭 FSR 값
    uint16_t fsrLutDown[MAX_LUT_SIZE];      // max -> 0° 1:1:1 매칭 FSR 값

    uint16_t pressureMax;

    LutCalibrator(uint8_t pin = DEFAULT_FLEX_PIN, const char *prefix = "m1_", uint8_t id = 1)
        : flexSensorPin(pin),
          motorId(id),
          extendLimitAngle(0),
          flexLimitAngle(0),
          lutSteps(0),
          hasFlexZero(false),
          isCalibrated(false),
          isPressureCalibrated(false),
          flexZeroAdc(0),
          flexAdcExtend(0),
          flexAdcFlex(0),
          pressureMax(DEFAULT_PRESSURE_MAX) {
        snprintf(nvsPrefix, sizeof(nvsPrefix), "%s", prefix);
        clearAllData();
    }

    void clearAllData() {
        extendLimitAngle = 0;
        flexLimitAngle = 0;
        lutSteps = 0;
        isCalibrated = false;
        isPressureCalibrated = false;
        flexAdcExtend = 0;
        flexAdcFlex = 0;
        pressureMax = DEFAULT_PRESSURE_MAX;
        for (int i = 0; i < MAX_LUT_SIZE; i++) {
            flexProfileUp[i] = 0;
            flexProfileDown[i] = 0;
            actualAngleUp[i] = 0;
            actualAngleDown[i] = 0;
            fsrLutUp[i] = 0;
            fsrLutDown[i] = 0;
        }
    }

    bool isFullyReady() const {
        return isCalibrated && isPressureCalibrated && lutSteps >= 2;
    }

    void configure(uint8_t pin, const char *prefix, uint8_t id) {
        flexSensorPin = pin;
        motorId = id;
        snprintf(nvsPrefix, sizeof(nvsPrefix), "%s", prefix);
    }

    static float adcToVoltage(uint16_t adc) {
        return ((float)adc / MAX_ADC_VAL) * 3.3f;
    }

    /**
     * @brief 20kΩ 풀다운 전압 분배 회로의 플렉스 ADC(또는 0.1 ADC) 값을 저항비(R_flex / R_pull)로 변환
     */
    static float adcToFlexResistanceRatio(uint16_t adc) {
        float safeAdc = (adc < FLEX_ADC_MIN_VALID) ? (float)FLEX_ADC_MIN_VALID : (float)adc;
        if (safeAdc > 4094.0f) safeAdc = 4094.0f;
        return (MAX_ADC_VAL / safeAdc) - 1.0f;
    }

    static float deciAdcToFlexResistanceRatio(uint16_t deciAdc) {
        float adc = constrain((float)deciAdc / 10.0f, (float)FLEX_ADC_MIN_VALID, 4094.0f);
        return (MAX_ADC_VAL / adc) - 1.0f;
    }

    /**
     * @brief 플렉스 센서 사분위 절사 평균(Interquartile Trimmed Mean) 0.1 ADC 정밀 읽기
     * @details 스파이크 노이즈(상·하위 25%)를 제거해 소형 서보혼·유격 환경의 미세 변화도 포착
     */
    uint16_t readFlexDeciAdc(int samples = 64) const {
        if (samples < 16) samples = 16;
        if (samples > 128) samples = 128;

        uint16_t buf[128];
        for (int i = 0; i < samples; i++) {
            buf[i] = (uint16_t)analogRead(flexSensorPin);
        }
        // 소규모 배열 삽입 정렬 (128개 이하에서 O(N^2)도 50us 미만)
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
        return (uint16_t)((sum * 10U + (midCount / 2U)) / midCount);
    }

    /**
     * @brief 플렉스 센서 정수 ADC 읽기 (절사 평균 기반 0~4095)
     */
    uint16_t readFlexAdc() const {
        return (uint16_t)((readFlexDeciAdc(32) + 5U) / 10U);
    }

    bool isFlexSensorValid(uint16_t adc) const {
        return (adc >= FLEX_ADC_MIN_VALID && adc <= FLEX_ADC_MAX_VALID);
    }

    bool hasReliableStallFeedback() const {
        return isCalibrated && (abs((int)flexAdcFlex - (int)flexAdcExtend) >= RELIABLE_STALL_SPAN_ADC);
    }

    void setFlexZero(uint16_t adc) {
        flexZeroAdc = adc;
        hasFlexZero = isFlexSensorValid(adc);
        if (!isCalibrated) {
            flexAdcExtend = adc;
        }
    }

    void setPressureMax(uint16_t maxP) {
        pressureMax = (uint16_t)constrain((int)maxP, MIN_VALID_PRESSURE_MAX, 4095);
    }

    /**
     * @brief 대기 중 중단/텔레메트리 콜백 확인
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

    static void smoothDeciProfile(uint16_t *arr, int maxIdx) {
        static uint16_t smoothTmp[MAX_LUT_SIZE];
        if (maxIdx < 2) return;
        for (int a = 0; a <= maxIdx; a++) {
            int lo = max(0, a - 2);
            int hi = min(maxIdx, a + 2);
            uint32_t sum = 0;
            uint32_t cnt = 0;
            for (int k = lo; k <= hi; k++) {
                sum += arr[k];
                cnt++;
            }
            smoothTmp[a] = (uint16_t)((sum + cnt / 2U) / cnt);
        }
        for (int a = 0; a <= maxIdx; a++) {
            arr[a] = smoothTmp[a];
        }
    }

    /**
     * @brief 0° -> 180°(최대각도) -> 0° 양방향 0.5초/1° 스윕 및 실제 손가락 각도 1:1 LUT 생성
     * @details 소형 서보혼·와이어 유격으로 초기/구간 변화량이 작아도 중간에 조기 종료하지 않고
     *          충분히(최소 180°까지 또는 큰 변위 후 10초간 완전 정지 시) 스윕한 뒤 평활화·한계각 확정 수행
     */
    bool runBidirectionalFlexSweep(
        Servo &servo,
        bool (*onStepCheckAbort)() = nullptr,
        void (*onProgress)(uint8_t angle, bool isUp, uint8_t maxAng, int16_t deltaDeciAdc) = nullptr,
        char *failReason = nullptr,
        size_t failReasonLen = 0) {
        static uint16_t tmpUp[MAX_LUT_SIZE];
        static uint16_t tmpDown[MAX_LUT_SIZE];
        memset(tmpUp, 0, sizeof(tmpUp));
        memset(tmpDown, 0, sizeof(tmpDown));

        // 0°로 이동 후 안정화
        servo.write(0);
        if (onProgress) onProgress(0, true, 180, 0);
        if (waitWithAbortCheck(CALIB_START_SETTLE_MS, onStepCheckAbort)) {
            if (failReason) snprintf(failReason, failReasonLen, "사용자 취소/비상 정지");
            return false;
        }

        uint16_t startDeci = readFlexDeciAdc(128);
        uint16_t startAdc = (uint16_t)((startDeci + 5U) / 10U);
        if (!isFlexSensorValid(startAdc)) {
            if (failReason) {
                snprintf(failReason, failReasonLen,
                         "플렉스 센서 ADC(%u)가 유효 범위(%u~%u) 밖입니다. 배선을 확인하세요.",
                         startAdc, FLEX_ADC_MIN_VALID, FLEX_ADC_MAX_VALID);
            }
            return false;
        }
        tmpUp[0] = startDeci;

        // 1단계: 0° -> 180° 상승 스윕 (0.5초당 1도)
        int stoppedAngle = 180;
        for (int angle = 1; angle <= 180; angle++) {
            servo.write(angle);
            int16_t prevDelta = (int16_t)((int)tmpUp[angle - 1] - (int)startDeci);
            if (onProgress) onProgress((uint8_t)angle, true, 180, prevDelta);
            if (waitWithAbortCheck(CALIB_SWEEP_STEP_MS, onStepCheckAbort)) {
                servo.write(0);
                if (failReason) snprintf(failReason, failReasonLen, "상승 스윕 중 사용자 취소");
                return false;
            }

            uint16_t curDeci = readFlexDeciAdc(128);
            tmpUp[angle] = curDeci;
            int16_t curDelta = (int16_t)((int)curDeci - (int)startDeci);
            if (onProgress) onProgress((uint8_t)angle, true, 180, curDelta);

            // 조기 종료는 120° 이상 & 큰 가동폭(60.0 ADC 이상) 도달 후 연속 20°(10초) 완전 정체 시에만 허용
            if (angle >= 120 && abs((int)curDeci - (int)startDeci) >= EARLY_STOP_MIN_SPAN_DECI) {
                uint16_t winMin = tmpUp[angle - EARLY_STOP_WINDOW_DEG];
                uint16_t winMax = winMin;
                for (int k = angle - EARLY_STOP_WINDOW_DEG + 1; k <= angle; k++) {
                    if (tmpUp[k] < winMin) winMin = tmpUp[k];
                    if (tmpUp[k] > winMax) winMax = tmpUp[k];
                }
                if ((int)(winMax - winMin) <= EARLY_STOP_FLAT_DECI) {
                    stoppedAngle = angle;
                    break;
                }
            }
        }

        // 상승 프로파일 평활화 후 전체 순수 변화폭 및 최대 한계각(정체 구간 제거) 산출
        smoothDeciProfile(tmpUp, stoppedAngle);

        uint16_t baseDeci = tmpUp[0];
        uint16_t peakDeci = baseDeci;
        int maxAbsDelta = 0;
        for (int a = 1; a <= stoppedAngle; a++) {
            int d = abs((int)tmpUp[a] - (int)baseDeci);
            if (d > maxAbsDelta) {
                maxAbsDelta = d;
                peakDeci = tmpUp[a];
            }
        }

        if (maxAbsDelta < MIN_TOTAL_FLEX_SPAN_DECI) {
            servo.write(0);
            if (failReason) {
                snprintf(failReason, failReasonLen,
                         "0°~180° 스윕 변화폭이 %.1f ADC로 너무 작습니다 (최소 1.5 ADC 필요, 시작=%.1f, 끝=%.1f). 와이어 연결을 확인하세요.",
                         (float)maxAbsDelta / 10.0f,
                         (float)baseDeci / 10.0f,
                         (float)tmpUp[stoppedAngle] / 10.0f);
            }
            return false;
        }

        // 180° 이전 각도에서 플렉스 센서가 변하지 않는 정체 구간이 있다면 그 시작 각도를 최대 각도로 확정
        int tolDeci = max(5, maxAbsDelta / 35);
        int detectedMaxInt = stoppedAngle;
        if (abs((int)tmpUp[stoppedAngle] - (int)peakDeci) <= tolDeci * 2) {
            for (int a = stoppedAngle; a >= 10; a--) {
                if (abs((int)tmpUp[a] - (int)tmpUp[stoppedAngle]) <= tolDeci) {
                    detectedMaxInt = a;
                } else {
                    break;
                }
            }
        }
        if (detectedMaxInt < 10) detectedMaxInt = min(10, stoppedAngle);
        uint8_t detectedMax = (uint8_t)detectedMaxInt;

        // 2단계: 정지 각도 -> 0° 부드러운 연속 하강 스윕 (0.5초당 1도, 와이어 유격 보완용 별도 저장)
        for (int angle = stoppedAngle; angle >= 0; angle--) {
            if (angle < stoppedAngle) {
                servo.write(angle);
                int16_t curDelta = (angle <= (int)detectedMax && angle + 1 <= stoppedAngle)
                                       ? (int16_t)((int)tmpDown[min(angle + 1, (int)detectedMax)] - (int)startDeci)
                                       : 0;
                if (onProgress) onProgress((uint8_t)min(angle, (int)detectedMax), false, detectedMax, curDelta);
                if (waitWithAbortCheck(CALIB_SWEEP_STEP_MS, onStepCheckAbort)) {
                    servo.write(0);
                    if (failReason) snprintf(failReason, failReasonLen, "하강 스윕 중 사용자 취소");
                    return false;
                }
            }
            if (angle <= (int)detectedMax) {
                uint16_t curDeci = readFlexDeciAdc(128);
                tmpDown[angle] = curDeci;
                if (onProgress) {
                    onProgress((uint8_t)angle, false, detectedMax, (int16_t)((int)curDeci - (int)startDeci));
                }
            }
        }
        smoothDeciProfile(tmpDown, detectedMax);

        // 스윕 완료 -> 0° 유지 및 데이터 커밋
        servo.write(0);
        extendLimitAngle = 0;
        flexLimitAngle = detectedMax;
        lutSteps = (uint16_t)detectedMax + 1;

        for (int a = 0; a <= detectedMax; a++) {
            flexProfileUp[a] = tmpUp[a];
            flexProfileDown[a] = tmpDown[a];
        }
        flexAdcExtend = (uint16_t)((flexProfileUp[0] + 5U) / 10U);
        flexAdcFlex = (uint16_t)((flexProfileUp[detectedMax] + 5U) / 10U);
        flexZeroAdc = flexAdcExtend;
        hasFlexZero = true;

        // 서보 각도별 플렉스 센서값으로부터 실제 손가락 각도(0.1° 단위) 1:1 LUT 생성
        buildActualAngleLutsFromProfiles();

        isCalibrated = true;
        // 모터 한계각이 새로 측정되었으므로 기존 FSR 1:1:1 LUT는 무효화 (다음 FSR 캘리 단계에서 재구축)
        isPressureCalibrated = false;
        for (int i = 0; i < MAX_LUT_SIZE; i++) {
            fsrLutUp[i] = 0;
            fsrLutDown[i] = 0;
        }
        return true;
    }

    /**
     * @brief 양방향 실측 플렉스 프로파일로부터 실제 손가락 각도 LUT(0.1° 단위) 계산
     * @details 상승/하강 각각 자체 양끝단으로 정규화해 하강 시 클리핑/드리프트 왜곡 방지
     */
    void buildActualAngleLutsFromProfiles() {
        if (lutSteps < 2) return;
        float rExtUp = deciAdcToFlexResistanceRatio(flexProfileUp[0]);
        float rFlxUp = deciAdcToFlexResistanceRatio(flexProfileUp[flexLimitAngle]);
        float rSpanUp = rFlxUp - rExtUp;

        float rExtDn = deciAdcToFlexResistanceRatio(flexProfileDown[0]);
        float rFlxDn = deciAdcToFlexResistanceRatio(flexProfileDown[flexLimitAngle]);
        float rSpanDn = rFlxDn - rExtDn;
        if (fabsf(rSpanDn) < 1e-5f) {
            rExtDn = rExtUp;
            rSpanDn = rSpanUp;
        }

        if (fabsf(rSpanUp) < 1e-5f) {
            for (uint16_t a = 0; a < lutSteps; a++) {
                actualAngleUp[a] = a * 10;
                actualAngleDown[a] = a * 10;
            }
            return;
        }

        for (uint16_t a = 0; a < lutSteps; a++) {
            float rUp = deciAdcToFlexResistanceRatio(flexProfileUp[a]);
            float uUp = constrain((rUp - rExtUp) / rSpanUp, 0.0f, 1.0f);
            actualAngleUp[a] = (uint16_t)roundf(uUp * (float)flexLimitAngle * 10.0f);

            float rDn = deciAdcToFlexResistanceRatio(flexProfileDown[a]);
            float uDn = constrain((rDn - rExtDn) / rSpanDn, 0.0f, 1.0f);
            actualAngleDown[a] = (uint16_t)roundf(uDn * (float)flexLimitAngle * 10.0f);
        }

        // 미세 노이즈로 인한 단조성 깨짐 방지 (실제 각도는 서보각 증가에 따라 비감소)
        for (uint16_t a = 1; a < lutSteps; a++) {
            if (actualAngleUp[a] < actualAngleUp[a - 1]) {
                actualAngleUp[a] = actualAngleUp[a - 1];
            }
            if (actualAngleDown[a] < actualAngleDown[a - 1]) {
                actualAngleDown[a] = actualAngleDown[a - 1];
            }
        }
    }

    /**
     * @brief 시간별 FSR 측정 데이터(t=0 ~ t=t_0)로부터 1:1:1 LUT 생성
     * @details 1. 실제 각도 값에서 ratio_n = (angle[n] - min) / (max - min) 계산 후 t_n = t_0 * ratio_n 시점의 FSR 추출
     *          2. 과하게 감소하는 구간(>15% peak)이 있으면 false 반환 -> 재측정 유도
     *          3. 약간 감소하는 구간이 있으면 근처 스파이크를 찾아 앞뒤 값의 평균으로 대체
     */
    bool buildFsrLutFromTimeSeries(
        const uint16_t *samples,
        const uint32_t *timesMs,
        int count,
        char *errMsg = nullptr,
        size_t errMsgLen = 0) {
        if (!isCalibrated || lutSteps < 2) {
            if (errMsg) snprintf(errMsg, errMsgLen, "모터 한계각 캘리브레이션이 먼저 완료되어야 합니다.");
            return false;
        }
        if (samples == nullptr || timesMs == nullptr || count < 5) {
            if (errMsg) snprintf(errMsg, errMsgLen, "FSR 측정 샘플 수가 너무 적습니다.");
            return false;
        }

        uint32_t t0 = timesMs[count - 1];
        uint16_t peakVal = samples[count - 1];
        if (t0 < 100 || peakVal < MIN_VALID_PRESSURE_MAX) {
            if (errMsg) {
                snprintf(errMsg, errMsgLen,
                         "최대 FSR 값(%u)이 너무 낮거나(%u 미만) 가압 시간(%lums)이 너무 짧습니다.",
                         peakVal, MIN_VALID_PRESSURE_MAX, (unsigned long)t0);
            }
            return false;
        }

        static uint16_t tmpUp[MAX_LUT_SIZE];
        static uint16_t tmpDown[MAX_LUT_SIZE];
        memset(tmpUp, 0, sizeof(tmpUp));
        memset(tmpDown, 0, sizeof(tmpDown));

        if (!extractAndFilterFsrList(actualAngleUp, samples, timesMs, count, t0, peakVal, tmpUp, errMsg, errMsgLen)) {
            return false;
        }
        if (!extractAndFilterFsrList(actualAngleDown, samples, timesMs, count, t0, peakVal, tmpDown, errMsg, errMsgLen)) {
            return false;
        }

        for (uint16_t i = 0; i < lutSteps; i++) {
            fsrLutUp[i] = tmpUp[i];
            fsrLutDown[i] = tmpDown[i];
        }
        setPressureMax(peakVal);
        isPressureCalibrated = true;
        return true;
    }

    /**
     * @brief 실시간 FSR 압력값을 1:1:1 LUT에서 찾아 목표 서보 각도(0 ~ flexLimitAngle)로 변환
     * @param pressure 영점 차감 및 필터링된 FSR 값
     * @param flexing true면 상승(0->max) LUT, false면 하강(max->0) LUT 사용 (와이어 유격 보완)
     */
    uint8_t mapPressureToServoAngle(uint16_t pressure, bool flexing) const {
        if (!isFullyReady()) return 0;
        const uint16_t *lut = flexing ? fsrLutUp : fsrLutDown;

        if (pressure == 0 || pressure <= lut[0]) return 0;
        if (pressure >= lut[lutSteps - 1]) return flexLimitAngle;

        // 이진 탐색으로 lut[hi] >= pressure 인 첫 인덱스 탐색
        int low = 1;
        int high = (int)lutSteps - 1;
        while (low < high) {
            int mid = low + (high - low) / 2;
            if (lut[mid] >= pressure) {
                high = mid;
            } else {
                low = mid + 1;
            }
        }
        int hi = low;
        int lo = hi - 1;
        if (lut[hi] <= lut[lo]) {
            return (uint8_t)hi;
        }
        float frac = (float)(pressure - lut[lo]) / (float)(lut[hi] - lut[lo]);
        float deg = (float)lo + constrain(frac, 0.0f, 1.0f);
        return (uint8_t)constrain((int)roundf(deg), 0, (int)flexLimitAngle);
    }

    /**
     * @brief 목표 서보 각도에 대응하는 목표 실제 손가락 각도(정수 °) 조회
     */
    uint8_t getTargetFingerAngle(uint8_t servoDeg, bool flexing) const {
        if (!isCalibrated || lutSteps < 2) return 0;
        uint8_t idx = (servoDeg >= lutSteps) ? (uint8_t)(lutSteps - 1) : servoDeg;
        uint16_t ang10 = flexing ? actualAngleUp[idx] : actualAngleDown[idx];
        return (uint8_t)constrain((int)roundf((float)ang10 / 10.0f), 0, 180);
    }

    /**
     * @brief 실시간 플렉스 센서 0.1 ADC로부터 현재 실제 손가락 각도(정수 °) 산출
     */
    uint8_t readCurrentFingerAngleFromDeci(uint16_t flexDeciAdc) const {
        uint16_t adc = (uint16_t)((flexDeciAdc + 5U) / 10U);
        if (!isCalibrated || lutSteps < 2 || !isFlexSensorValid(adc)) return 0;
        float rExt = deciAdcToFlexResistanceRatio(flexProfileUp[0]);
        float rFlx = deciAdcToFlexResistanceRatio(flexProfileUp[flexLimitAngle]);
        float rSpan = rFlx - rExt;
        if (fabsf(rSpan) < 1e-5f) return 0;

        float rCur = deciAdcToFlexResistanceRatio(flexDeciAdc);
        float u = constrain((rCur - rExt) / rSpan, 0.0f, 1.0f);
        return (uint8_t)constrain((int)roundf(u * (float)flexLimitAngle), 0, (int)flexLimitAngle);
    }

    /**
     * @brief 실시간 플렉스 센서 정수 ADC로부터 현재 실제 손가락 각도(정수 °) 산출
     */
    uint8_t readCurrentFingerAngle(uint16_t flexAdc) const {
        return readCurrentFingerAngleFromDeci((uint16_t)(flexAdc * 10U));
    }

    /**
     * @brief NVS에 양방향 1:1:1 LUT 및 기준점 즉시 저장
     */
    void saveToNvs(Preferences &prefs) const {
        char key[16];
        snprintf(key, sizeof(key), "%sver", nvsPrefix);
        prefs.putUChar(key, LUT_NVS_VERSION);

        snprintf(key, sizeof(key), "%sext_lim", nvsPrefix);
        prefs.putUChar(key, extendLimitAngle);

        snprintf(key, sizeof(key), "%sflx_lim", nvsPrefix);
        prefs.putUChar(key, flexLimitAngle);

        snprintf(key, sizeof(key), "%slut_stp", nvsPrefix);
        prefs.putUShort(key, lutSteps);

        snprintf(key, sizeof(key), "%sfz_adc", nvsPrefix);
        prefs.putUShort(key, flexZeroAdc);

        snprintf(key, sizeof(key), "%sfz_ok", nvsPrefix);
        prefs.putBool(key, hasFlexZero);

        snprintf(key, sizeof(key), "%sadc_ext", nvsPrefix);
        prefs.putUShort(key, flexAdcExtend);

        snprintf(key, sizeof(key), "%sadc_flx", nvsPrefix);
        prefs.putUShort(key, flexAdcFlex);

        snprintf(key, sizeof(key), "%sis_cal", nvsPrefix);
        prefs.putBool(key, isCalibrated);

        snprintf(key, sizeof(key), "%sp_cal", nvsPrefix);
        prefs.putBool(key, isPressureCalibrated);

        snprintf(key, sizeof(key), "%sp_max", nvsPrefix);
        prefs.putUShort(key, pressureMax);

        // 양방향 프로파일 및 1:1:1 LUT 저장
        snprintf(key, sizeof(key), "%sfp_up", nvsPrefix);
        prefs.putBytes(key, flexProfileUp, sizeof(flexProfileUp));

        snprintf(key, sizeof(key), "%sfp_dn", nvsPrefix);
        prefs.putBytes(key, flexProfileDown, sizeof(flexProfileDown));

        snprintf(key, sizeof(key), "%saa_up", nvsPrefix);
        prefs.putBytes(key, actualAngleUp, sizeof(actualAngleUp));

        snprintf(key, sizeof(key), "%saa_dn", nvsPrefix);
        prefs.putBytes(key, actualAngleDown, sizeof(actualAngleDown));

        snprintf(key, sizeof(key), "%sfs_up", nvsPrefix);
        prefs.putBytes(key, fsrLutUp, sizeof(fsrLutUp));

        snprintf(key, sizeof(key), "%sfs_dn", nvsPrefix);
        prefs.putBytes(key, fsrLutDown, sizeof(fsrLutDown));

        Serial.printf("[NVS #%u] 1:1:1 양방향 LUT 저장 완료 (0°~%u°, %u단계, 모터=%s, FSR=%s, max=%u)\n",
                      motorId, flexLimitAngle, lutSteps,
                      isCalibrated ? "OK" : "미보정",
                      isPressureCalibrated ? "OK" : "미보정",
                      pressureMax);
    }

    /**
     * @brief NVS에서 양방향 1:1:1 LUT 로드 (구버전/미보정 시 arccos 생성 없이 미보정 상태 유지)
     */
    bool loadFromNvs(Preferences &prefs) {
        clearAllData();
        char key[16];
        snprintf(key, sizeof(key), "%sver", nvsPrefix);
        uint8_t ver = prefs.getUChar(key, 0);
        if (ver != LUT_NVS_VERSION) {
            Serial.printf("[NVS #%u] 저장된 1:1:1 LUT 없음 (버전=%u) -> 캘리브레이션 필요\n", motorId, ver);
            return false;
        }

        snprintf(key, sizeof(key), "%sfz_adc", nvsPrefix);
        flexZeroAdc = prefs.getUShort(key, 0);
        snprintf(key, sizeof(key), "%sfz_ok", nvsPrefix);
        hasFlexZero = prefs.getBool(key, false);

        snprintf(key, sizeof(key), "%sext_lim", nvsPrefix);
        extendLimitAngle = prefs.getUChar(key, 0);
        snprintf(key, sizeof(key), "%sflx_lim", nvsPrefix);
        flexLimitAngle = prefs.getUChar(key, 0);
        snprintf(key, sizeof(key), "%sis_cal", nvsPrefix);
        isCalibrated = prefs.getBool(key, false);
        snprintf(key, sizeof(key), "%sp_cal", nvsPrefix);
        isPressureCalibrated = prefs.getBool(key, false);
        snprintf(key, sizeof(key), "%sp_max", nvsPrefix);
        pressureMax = prefs.getUShort(key, DEFAULT_PRESSURE_MAX);
        snprintf(key, sizeof(key), "%sadc_ext", nvsPrefix);
        flexAdcExtend = prefs.getUShort(key, 0);
        snprintf(key, sizeof(key), "%sadc_flx", nvsPrefix);
        flexAdcFlex = prefs.getUShort(key, 0);

        if (flexLimitAngle > 180 || flexLimitAngle < 5 || !isCalibrated) {
            clearAllData();
            return false;
        }
        extendLimitAngle = 0;
        lutSteps = (uint16_t)flexLimitAngle + 1;

        auto loadArr = [&](const char *suffix, uint16_t *dst) -> bool {
            char k[16];
            snprintf(k, sizeof(k), "%s%s", nvsPrefix, suffix);
            if (!prefs.isKey(k) || prefs.getBytesLength(k) != sizeof(flexProfileUp)) {
                return false;
            }
            prefs.getBytes(k, dst, sizeof(flexProfileUp));
            return true;
        };

        if (!loadArr("fp_up", flexProfileUp) ||
            !loadArr("fp_dn", flexProfileDown) ||
            !loadArr("aa_up", actualAngleUp) ||
            !loadArr("aa_dn", actualAngleDown)) {
            clearAllData();
            return false;
        }

        if (isPressureCalibrated) {
            if (!loadArr("fs_up", fsrLutUp) || !loadArr("fs_dn", fsrLutDown)) {
                isPressureCalibrated = false;
            }
        }

        Serial.printf("[NVS #%u] 1:1:1 양방향 LUT 로드 완료 (0°~%u°, %u단계, FSR=%s, max=%u)\n",
                      motorId, flexLimitAngle, lutSteps,
                      isPressureCalibrated ? "완료" : "미보정",
                      pressureMax);
        return isFullyReady();
    }

private:
    static uint16_t interpolateAtTime(const uint16_t *samples, const uint32_t *timesMs, int count, float targetT) {
        if (targetT <= (float)timesMs[0]) return samples[0];
        if (targetT >= (float)timesMs[count - 1]) return samples[count - 1];

        int lo = 0;
        int hi = count - 1;
        while (lo + 1 < hi) {
            int mid = lo + (hi - lo) / 2;
            if ((float)timesMs[mid] <= targetT) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        uint32_t dt = timesMs[hi] - timesMs[lo];
        if (dt == 0) return samples[hi];
        float frac = (targetT - (float)timesMs[lo]) / (float)dt;
        float val = (1.0f - frac) * (float)samples[lo] + frac * (float)samples[hi];
        return (uint16_t)constrain((int)roundf(val), 0, 4095);
    }

    bool extractAndFilterFsrList(
        const uint16_t *actualAngles,
        const uint16_t *samples,
        const uint32_t *timesMs,
        int count,
        uint32_t t0,
        uint16_t peakVal,
        uint16_t *outFsr,
        char *errMsg,
        size_t errMsgLen) const {
        // 1. 실제 각도의 최솟값/최댓값 탐색
        uint16_t minAng = actualAngles[0];
        uint16_t maxAng = actualAngles[0];
        for (uint16_t n = 1; n < lutSteps; n++) {
            if (actualAngles[n] < minAng) minAng = actualAngles[n];
            if (actualAngles[n] > maxAng) maxAng = actualAngles[n];
        }

        // 2. t = t_0 * (n번째 값 - 최솟값) / (최댓값 - 최솟값) 시점의 FSR 추출
        for (uint16_t n = 0; n < lutSteps; n++) {
            float ratio = (maxAng > minAng)
                              ? ((float)((int)actualAngles[n] - (int)minAng) / (float)(maxAng - minAng))
                              : ((float)n / (float)(lutSteps - 1));
            ratio = constrain(ratio, 0.0f, 1.0f);
            float tn = (float)t0 * ratio;
            outFsr[n] = interpolateAtTime(samples, timesMs, count, tn);
        }

        // 3. 과도한 감소(최대치의 15% 초과) 검사 -> 단일 포인트 스파이크가 아니면 재측정 요구
        float excessiveThresh = max(30.0f, (float)peakVal * FSR_EXCESSIVE_DROP_RATIO);
        uint16_t runningMax = outFsr[0];
        for (uint16_t n = 1; n < lutSteps; n++) {
            if (outFsr[n] > runningMax) {
                runningMax = outFsr[n];
            } else {
                float drop = (float)(runningMax - outFsr[n]);
                if (drop > excessiveThresh) {
                    // 직전 1개 값만 비정상적으로 튄 스파이크인지 확인
                    bool isSingleSpike = (n >= 2 && outFsr[n - 1] == runningMax &&
                                          (float)((int)outFsr[n - 2] - (int)outFsr[n]) <= excessiveThresh);
                    if (!isSingleSpike) {
                        if (errMsg) {
                            snprintf(errMsg, errMsgLen,
                                     "FSR 값이 과하게 감소함 (단계 %u: 최고 %u -> %u, 감소폭 %.0f > 허용 %.0f). 다시 측정하세요.",
                                     n, runningMax, outFsr[n], drop, excessiveThresh);
                        }
                        return false;
                    }
                }
            }
        }

        // 4. 약간 감소하는 부분 근처에서 튀는 값을 찾아 앞뒤 값의 평균으로 대체
        for (int pass = 0; pass < 12; pass++) {
            bool changed = false;
            for (uint16_t n = 1; n < lutSteps; n++) {
                if (outFsr[n] < outFsr[n - 1]) {
                    // n-1(위로 튄 스파이크) vs n(아래로 튄 딥) 중 어느 쪽이 주변 평균에서 더 벗어났는지 판별
                    float devPrev = -1.0f;
                    float devCur = -1.0f;
                    if (n >= 2) {
                        float avgPrev = 0.5f * ((float)outFsr[n - 2] + (float)outFsr[n]);
                        devPrev = fabsf((float)outFsr[n - 1] - avgPrev);
                    }
                    if (n + 1 < lutSteps) {
                        float avgCur = 0.5f * ((float)outFsr[n - 1] + (float)outFsr[n + 1]);
                        devCur = fabsf((float)outFsr[n] - avgCur);
                    }

                    if (devPrev >= devCur && n >= 2) {
                        outFsr[n - 1] = (uint16_t)(((uint32_t)outFsr[n - 2] + (uint32_t)outFsr[n]) / 2U);
                        changed = true;
                    } else if (n + 1 < lutSteps) {
                        outFsr[n] = (uint16_t)(((uint32_t)outFsr[n - 1] + (uint32_t)outFsr[n + 1]) / 2U);
                        changed = true;
                    }
                }
            }
            if (!changed) break;
        }

        // 5. 최종 단조 비감소 보장 (역매핑 안정성 확보)
        outFsr[0] = 0;
        for (uint16_t n = 1; n < lutSteps; n++) {
            if (outFsr[n] < outFsr[n - 1]) {
                outFsr[n] = outFsr[n - 1];
            }
        }
        outFsr[lutSteps - 1] = peakVal;
        return true;
    }
};

#endif // LUT_CALIBRATOR_H
