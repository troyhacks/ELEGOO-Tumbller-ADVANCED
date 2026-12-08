#include "ADRCController.h"

#ifdef ENABLE_ADVANCED_CONTROLLERS

/**
 * ARCHITECTURE SPECIFICATION:
 * Module: Linear Active Disturbance Rejection Controller (LADRC) Implementation
 * Rationale:
 *   - Provides explicit separation between Classic Cascade PID and LADRC.
 */

ADRCController::ADRCController()
    : z1(0.0f), z2(0.0f), z3(0.0f), last_u(0.0f) {}

void ADRCController::setParams(const ADRCParameters &p) { params = p; }

void ADRCController::reset() {
    z1 = 0.0f;
    z2 = 0.0f;
    z3 = 0.0f;
    last_u = 0.0f;
}

float ADRCController::compute(float current_angle, float gyro_x, float dt) {
    float beta1 = 3.0f * params.omega_o;
    float beta2 = 3.0f * params.omega_o * params.omega_o;
    float beta3 = params.omega_o * params.omega_o * params.omega_o;

    float kp_adrc = params.omega_c * params.omega_c;
    float kd_adrc = 2.0f * params.omega_c;

    // Linear Extended State Observer (LESO)
    float e = z1 - current_angle;
    z1 += (z2 - beta1 * e) * dt;
    z2 += (z3 - beta2 * e + params.b0 * last_u) * dt;
    z3 += (-beta3 * e) * dt;

    // Anti-windup clamping for total disturbance observer
    z3 = constrain(z3, -1000.0f, 1000.0f);

    // Linear State Error Feedback (LSEF)
    float e0 = params.target_angle - z1;
    float u0 = kp_adrc * e0 - kd_adrc * z2;

    float u = (u0 - z3) / params.b0;
    last_u = u;

    return -u; // Return PWM equivalent
}

#endif // ENABLE_ADVANCED_CONTROLLERS
