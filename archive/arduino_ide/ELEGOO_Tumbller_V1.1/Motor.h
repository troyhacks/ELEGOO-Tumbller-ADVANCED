#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include "Pins.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: TB6612FNG Dual H-Bridge Motor Control & Quadrature Encoder Accumulation
 * Rationale: Isolates low-level PWM/Direction pin toggling and raw ISR count fetching.
 */

class MotorDriver {
public:
    MotorDriver();
    void begin();
    void setSpeeds(int left_pwm, int right_pwm);
    void stop();
    void enable(bool state);

    static void handleLeftEncoderISR();
    static void handleRightEncoderISR();

    void getAndResetEncoderCounts(int32_t &left_count, int32_t &right_count);

private:
    static volatile int32_t left_encoder_count;
    static volatile int32_t right_encoder_count;
};

#endif // MOTOR_H
