#ifndef ADRC_CONTROLLER_H
#define ADRC_CONTROLLER_H

// ==============================================================================
// EXPERIMENTAL CONTROLLERS
// ==============================================================================
// These controllers (ADRC, Cascade LQR) require higher loop frequencies 
// (e.g., >500Hz) and lower latency than the current ATmega328P can provide.
// They are disabled by default to save flash memory and prevent usage on
// incompatible 8-bit hardware, but are preserved here as a reference for 
// future 32-bit MCU upgrades (e.g., ESP32, STM32).
// To enable, uncomment the definition below.
// #define ENABLE_ADVANCED_CONTROLLERS
// ==============================================================================

#ifdef ENABLE_ADVANCED_CONTROLLERS

#include <Arduino.h>

/**
 * ARCHITECTURE SPECIFICATION:
 * Module: Linear Active Disturbance Rejection Controller (LADRC)
 * Rationale:
 *   - Standalone module for LADRC experimentation on TWIP balancing robots.
 *   - Implements 3rd order Linear Extended State Observer (LESO) to estimate
 *     system states (z1=Angle, z2=Angular Velocity) and Total Disturbance (z3).
 */

struct ADRCParameters {
    float b0 = 3.0f;       // Control gain factor
    float omega_c = 15.0f; // Controller bandwidth
    float omega_o = 45.0f; // Observer bandwidth (3x omega_c)
    float target_angle = -1.3f;
};

class ADRCController {
public:
    ADRCController();
    void setParams(const ADRCParameters &params);
    void reset();

    float compute(float current_angle, float gyro_x, float dt = 0.005f);

    float getZ1() const { return z1; }
    float getZ2() const { return z2; }
    float getZ3() const { return z3; }

private:
    ADRCParameters params;

    // Observer States
    float z1;     // Estimated Angle
    float z2;     // Estimated Angular Velocity
    float z3;     // Estimated Total Disturbance
    float last_u; // Previous control signal
};

#endif // ENABLE_ADVANCED_CONTROLLERS
#endif // ADRC_CONTROLLER_H
