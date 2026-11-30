/**
 * @file uno_servo.h
 * @brief Arduino Uno (ATmega328P) 하드웨어 Timer1 기반 50Hz 서보 PWM 드라이버
 * @details - D9(OC1A), D10(OC1B) 핀을 16-bit Timer1 Mode 14 Fast PWM으로 직접 구동
 *          - ICR1 = 39999 (16MHz / 8 prescaler = 0.5us/tick -> 정확히 20,000us = 50.000Hz)
 *          - 소프트웨어 인터럽트(ISR) 없이 하드웨어 출력 비교로 동작하므로 시리얼 통신 중에도 지터 0us 보장
 */

#ifndef UNO_SERVO_H
#define UNO_SERVO_H

#include <Arduino.h>
#include <avr/io.h>

class UnoServo {
public:
  UnoServo()
      : pin_(255),
        minUs_(500),
        maxUs_(2500),
        lastUs_(500),
        attached_(false),
        hasWritten_(false) {}

  void attach(uint8_t pin, uint16_t minUs = 500, uint16_t maxUs = 2500) {
    if (pin != 9 && pin != 10) {
      return;
    }
    if (minUs > maxUs) {
      uint16_t tmp = minUs;
      minUs = maxUs;
      maxUs = tmp;
    }
    pin_ = pin;
    minUs_ = minUs;
    maxUs_ = maxUs;
    if (!hasWritten_ || lastUs_ < minUs_ || lastUs_ > maxUs_) {
      lastUs_ = minUs_;
    }

    ensureTimer1Configured();

    uint16_t ticks = lastUs_ * 2U;
    uint8_t sreg = SREG;
    cli();
    if (pin_ == 9) {
      OCR1A = ticks;
    } else {
      OCR1B = ticks;
    }
    SREG = sreg;

    digitalWrite(pin_, LOW);
    pinMode(pin_, OUTPUT);

    sreg = SREG;
    cli();
    if (pin_ == 9) {
      TCCR1A = (TCCR1A & ~_BV(COM1A0)) | _BV(COM1A1);
    } else {
      TCCR1A = (TCCR1A & ~_BV(COM1B0)) | _BV(COM1B1);
    }
    SREG = sreg;
    attached_ = true;
  }

  void detach() {
    if (!attached_) {
      return;
    }
    uint8_t sreg = SREG;
    cli();
    if (pin_ == 9) {
      TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0));
    } else if (pin_ == 10) {
      TCCR1A &= ~(_BV(COM1B1) | _BV(COM1B0));
    }
    SREG = sreg;
    digitalWrite(pin_, LOW);
    attached_ = false;
  }

  void writeMicroseconds(uint16_t us) {
    if (us < minUs_) {
      us = minUs_;
    } else if (us > maxUs_) {
      us = maxUs_;
    }
    lastUs_ = us;
    hasWritten_ = true;
    if (!attached_) {
      return;
    }
    uint16_t ticks = us * 2U;
    uint8_t sreg = SREG;
    cli();
    if (pin_ == 9) {
      OCR1A = ticks;
    } else if (pin_ == 10) {
      OCR1B = ticks;
    }
    SREG = sreg;
  }

  void write(int angle) {
    if (angle < 0) {
      angle = 0;
    } else if (angle > 180) {
      angle = 180;
    }
    uint16_t span = maxUs_ - minUs_;
    uint16_t us = minUs_ + (uint16_t)(((uint32_t)span * (uint32_t)angle + 90UL) / 180UL);
    writeMicroseconds(us);
  }

  bool attached() const { return attached_; }

private:
  uint8_t pin_;
  uint16_t minUs_;
  uint16_t maxUs_;
  uint16_t lastUs_;
  bool attached_;
  bool hasWritten_;

  static void ensureTimer1Configured() {
    static bool initialized = false;
    if (initialized) {
      return;
    }
    uint8_t sreg = SREG;
    cli();
    TCCR1A = (TCCR1A & ~(_BV(WGM10) | _BV(COM1A0) | _BV(COM1B0))) | _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
    ICR1 = 39999U;
    TCNT1 = 0U;
    SREG = sreg;
    initialized = true;
  }
};

using Servo = UnoServo;

#endif // UNO_SERVO_H
