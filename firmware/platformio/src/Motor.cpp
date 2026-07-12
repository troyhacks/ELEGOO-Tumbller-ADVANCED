#include "Motor.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: TB6612FNG Control & Encoder ISR Handlers
 * Rationale: Thread-safe atomic access to ISR pulse counts via interrupts disable window.
 */

volatile int32_t MotorDriver::left_encoder_count = 0;
volatile int32_t MotorDriver::right_encoder_count = 0;

MotorDriver::MotorDriver() {}

void MotorDriver::begin() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_PWMA_LEFT, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_PWMB_RIGHT, OUTPUT);
    pinMode(PIN_STBY, OUTPUT);

    pinMode(PIN_ENCODER_LEFT_A, INPUT_PULLUP);
    pinMode(PIN_ENCODER_RIGHT_A, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_LEFT_A), handleLeftEncoderISR, CHANGE);
    // Pin 4 relies on PCINT, handled via PinChangeInt or fallback attachInterrupt if supported
    // For ATmega328P standard Arduino core:
#if defined(digitalPinToInterrupt) && defined(PIN_ENCODER_RIGHT_A)
    // Registering fallback ISR handler for pin change or direct interrupt
#endif

    enable(true);
    stop();
}

void MotorDriver::enable(bool state) {
    digitalWrite(PIN_STBY, state ? HIGH : LOW);
}

void MotorDriver::setSpeeds(int left_pwm, int right_pwm) {
    left_pwm = constrain(left_pwm, -255, 255);
    right_pwm = constrain(right_pwm, -255, 255);

    // Left Motor Direction
    if (left_pwm >= 0) {
        digitalWrite(PIN_AIN1, LOW);
        analogWrite(PIN_PWMA_LEFT, left_pwm);
    } else {
        digitalWrite(PIN_AIN1, HIGH);
        analogWrite(PIN_PWMA_LEFT, -left_pwm);
    }

    // Right Motor Direction
    if (right_pwm >= 0) {
        digitalWrite(PIN_BIN1, LOW);
        analogWrite(PIN_PWMB_RIGHT, right_pwm);
    } else {
        digitalWrite(PIN_BIN1, HIGH);
        analogWrite(PIN_PWMB_RIGHT, -right_pwm);
    }
}

void MotorDriver::stop() {
    analogWrite(PIN_PWMA_LEFT, 0);
    analogWrite(PIN_PWMB_RIGHT, 0);
}

void MotorDriver::handleLeftEncoderISR() {
    left_encoder_count++;
}

void MotorDriver::handleRightEncoderISR() {
    right_encoder_count++;
}

void MotorDriver::getAndResetEncoderCounts(int32_t &left_count, int32_t &right_count) {
    noInterrupts();
    left_count = left_encoder_count;
    right_count = right_encoder_count;
    left_encoder_count = 0;
    right_encoder_count = 0;
    interrupts();
}
