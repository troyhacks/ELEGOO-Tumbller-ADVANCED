#include "Motor.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: TB6612FNG Control & Encoder ISR Handlers
 * Rationale: Thread-safe atomic access to ISR pulse counts via interrupts disable window.
 */

volatile int32_t MotorDriver::left_encoder_count = 0;
volatile int32_t MotorDriver::right_encoder_count = 0;

// ---------------------------------------------------------------------------
// [C1] RIGHT ENCODER -> PIN CHANGE INTERRUPT (PCINT)
// ---------------------------------------------------------------------------
// PIN_ENCODER_RIGHT_A (pin 4 / PD4) is NOT one of the ATmega328P hardware
// EXTINT pins, so attachInterrupt() cannot be used for it:
// digitalPinToInterrupt(4) returns NOT_AN_INTERRUPT on this MCU.
//
// PD4 IS however a pin-change interrupt source: PCINT16, which lives in
// PCINT group 2 (PCINT16..PCINT23 -> interrupt vector PCINT2_vect).
// Masking PCINT16 alone makes the vector fire on every edge of PD4.
//
// The LEFT encoder (pin 2 / PD2) stays on INT0 via attachInterrupt() because
// PD2 is a real EXTINT pin and keeps its lower interrupt latency.
//
// Both wheels count one tick per signal edge (CHANGE semantics), so the two
// channels stay directly comparable and the averaged speed is meaningful.
// ---------------------------------------------------------------------------
#if defined(PCMSK2) && defined(PCINT16)
static volatile uint8_t last_right_encoder_state = 0;

ISR(PCINT2_vect) {
    // PD4 is the only masked pin in group 2, so entering the vector means PD4
    // changed state. Compare anyway so the logic stays correct if another
    // pin is ever added to the mask.
    uint8_t state = PIND & _BV(PIND4);
    if (state != last_right_encoder_state) {
        last_right_encoder_state = state;
        MotorDriver::handleRightEncoderISR();
    }
    PCIFR = _BV(PCIF2); // Write-1-to-clear the group 2 flag
}
#endif

MotorDriver::MotorDriver() {}

void MotorDriver::begin() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_PWMA_LEFT, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_PWMB_RIGHT, OUTPUT);
    pinMode(PIN_STBY, OUTPUT);

    pinMode(PIN_ENCODER_LEFT_A, INPUT_PULLUP);
    pinMode(PIN_ENCODER_RIGHT_A, INPUT_PULLUP);

    // Left encoder (PD2) -> INT0 hardware interrupt.
    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_LEFT_A), handleLeftEncoderISR, CHANGE);

    // Right encoder (PD4) -> PCINT group 2.
#if defined(PCMSK2) && defined(PCINT16)
    last_right_encoder_state = PIND & _BV(PIND4);
    PCIFR = _BV(PCIF2);   // Clear any stale pending flag before arming.
    PCMSK2 |= _BV(PCINT16);
    PCICR |= _BV(PCIE2);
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
    // Save/restore SREG instead of a bare interrupts(): this must not re-enable
    // interrupts that the caller had deliberately disabled.
    uint8_t sreg = SREG;
    cli();
    left_count = left_encoder_count;
    right_count = right_encoder_count;
    left_encoder_count = 0;
    right_encoder_count = 0;
    SREG = sreg;
}
