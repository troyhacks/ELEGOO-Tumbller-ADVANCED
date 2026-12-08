#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>
#include "RobotParams.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Production Cascade PID Controller
 * Rationale:
 *   - Parameters sourced from central RobotParams.h (generated from robot_params.json)
 */

struct PIDParameters {
  // ---- Inner Balance PD Loop ----
  float kp_balance = RobotParams::KP_BALANCE;
  float ki_balance = RobotParams::KI_BALANCE;
  float kd_balance = RobotParams::KD_BALANCE;

  // ---- Outer Speed PI Loop ----
  float kp_speed = RobotParams::KP_SPEED;
  float ki_speed = RobotParams::KI_SPEED;

  // ---- Yaw Stabilizer PD Loop ----
  float kp_turn = RobotParams::KP_TURN;
  float kd_turn = RobotParams::KD_TURN;

  float target_angle = RobotParams::TARGET_ANGLE_DEG;
  float dead_band_deg = RobotParams::DEAD_BAND_DEG;
  bool speed_loop_enabled = RobotParams::SPEED_LOOP_ENABLED;
};

class PIDController {
public:
  PIDController();
  void setParams(const PIDParameters &params);
  void reset();

  void compute(float current_angle, float gyro_x, float gyro_z,
               int32_t left_encoder, int32_t right_encoder, int target_speed,
               int target_turn, int &out_left_pwm, int &out_right_pwm);

  void startAutoTune();
  bool runAutoTune(float current_angle, int &out_pwm, PIDParameters &out_params);

  void printTelemetry(Print &out, float current_angle, float ax, float ay, float az, float balance_pwm);

private:
  PIDParameters params;

  float speed_filter;
  float speed_integral;
  int speed_loop_counter;
  float accumulated_raw_speed;
  float speed_pwm_output;

  // Ramped speed setpoint. The commanded target is approached gradually so a
  // new command does not produce a full-scale PWM step in the balance loop.
  float ramped_speed_target;

  float speed_output;
  float turn_output;

  // Relay Auto-Tuner States
  bool at_active;
  float at_relay_amp;
  float at_max_angle;
  float at_min_angle;
  unsigned long at_last_cross_time;
  float at_period_sum;
  float at_amp_sum;
  int at_cycles;
  bool at_last_sign;

  // Real-Time Adaptive Tuner States
  float ad_max_err;
  float ad_min_err;
  unsigned long ad_last_cross_time;
  unsigned long ad_first_cross_time;
  float ad_period_sum;
  int ad_swing_count;
  bool ad_last_sign;
};

#endif // PID_CONTROLLER_H
