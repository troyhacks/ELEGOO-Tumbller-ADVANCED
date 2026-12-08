#include "PIDController.h"
#include "SerialOut.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Production Cascade PID Controller Implementation
 * Rationale:
 *   - Outer Speed Loop runs at 200Hz (5ms) with zero phase delay low-pass filtering.
 *   - Inner Angle Loop runs at 200Hz (5ms) with soft non-linear output limiting.
 *   - Yaw Stabilizer PD Loop dampens rotational spin.
 */

PIDController::PIDController()
    : speed_filter(0.0f), speed_integral(0.0f),
      speed_loop_counter(0), accumulated_raw_speed(0.0f), speed_pwm_output(0.0f),
      ramped_speed_target(0.0f),
      speed_output(0.0f), turn_output(0.0f),
      at_active(false), at_relay_amp(100.0f), at_max_angle(0.0f), at_min_angle(0.0f),
      at_last_cross_time(0), at_period_sum(0.0f), at_amp_sum(0.0f), at_cycles(0), at_last_sign(false),
      ad_max_err(0.0f), ad_min_err(0.0f), ad_last_cross_time(0), ad_first_cross_time(0),
      ad_period_sum(0.0f), ad_swing_count(0), ad_last_sign(false)
{
}

void PIDController::setParams(const PIDParameters &p) { params = p; }

void PIDController::reset() {
  speed_filter = 0.0f;
  speed_integral = 0.0f;
  speed_loop_counter = 0;
  accumulated_raw_speed = 0.0f;
  speed_pwm_output = 0.0f;
  ramped_speed_target = 0.0f;
  speed_output = 0.0f;
  turn_output = 0.0f;
}

void PIDController::compute(float current_angle, float gyro_x, float gyro_z,
                            int32_t left_encoder, int32_t right_encoder,
                            int target_speed, int target_turn,
                            int &out_left_pwm, int &out_right_pwm) {

  // 1. Calculate base errors
  float angle_error = current_angle - params.target_angle;

  // 1. Decoupled 100Hz Speed PI Loop (Eliminates high-frequency quantization wobble but maintains fast response)

  accumulated_raw_speed += (left_encoder + right_encoder) * 0.5f;

  speed_loop_counter++;
  
  // 1. Decoupled Speed PI Loop (25Hz - Exactly matches Manufacturer's 40ms timer)
  // [MANUFACTURER INSIGHT]: Instead of Cascade (target lean), use Parallel LQR!
  // Speed directly adds to PWM, bypassing balance angle non-linearities and clamps.
  if (speed_loop_counter >= 8) { // 8 * 5ms = 40ms (25Hz) Manufacturer Match
      speed_loop_counter = 0;
      
      if (params.speed_loop_enabled) {
          // SPEED_SCALE trims the measured speed against the manufacturer's
          // units. It is 1.0 with both encoder channels working, which is what
          // makes the speed setpoints (40 manual, 80 for the app) mean the same
          // thing they meant on the manufacturer's firmware.
          float raw_speed = accumulated_raw_speed * RobotParams::SPEED_SCALE;
          accumulated_raw_speed = 0.0f;

          // Low-pass EMA filter (Match manufacturer's 0.7/0.3 exactly at 25Hz)
          speed_filter = (speed_filter * (1.0f - RobotParams::SPEED_EMA_ALPHA)) + (raw_speed * RobotParams::SPEED_EMA_ALPHA);

          // Apply deadband
          if (fabs(speed_filter) < RobotParams::SPEED_DEADBAND) {
              speed_filter = 0.0f;
          }

          // --- Ramped speed setpoint ---
          // The commanded target is approached gradually. Without this a
          // command (e.g. the app's +80) would appear as a full-scale error
          // on the very first update and slam the balance loop with a
          // saturated PWM step.
          float setpoint_delta = (float)target_speed - ramped_speed_target;
          if (setpoint_delta > RobotParams::SPEED_SETPOINT_RATE) {
              setpoint_delta = RobotParams::SPEED_SETPOINT_RATE;
          } else if (setpoint_delta < -RobotParams::SPEED_SETPOINT_RATE) {
              setpoint_delta = -RobotParams::SPEED_SETPOINT_RATE;
          }
          ramped_speed_target += setpoint_delta;

          float speed_err = speed_filter - ramped_speed_target;

          // --- USER REQUEST: Continuous Inverse Proportional Gate (Anti-Windup) ---
          // Replaces discontinuous branches and gracefully eliminates absolute position locking.
          // When pushed or lifted in air, high speed error increases the denominator,
          // instantly dropping the decay factor and evaporating the integral memory.
          // When settled, speed_err nears 0, decay approaches 1.0 (pure integral holding force).
          float dynamic_decay = 1.0f / (1.0f + 0.005f * fabs(speed_err));

          speed_integral = (speed_integral * dynamic_decay) + speed_err;

          // Manufacturer clamp is 3000. This allows it to fight back strongly!
          speed_integral = constrain(speed_integral, -3000.0f, 3000.0f);

          // [SPEED-LOOP STRUCTURE] The P term acts on the MEASURED speed and the
          // target only enters through the integral - the manufacturer's layout.
          //
          // Putting the target into the P term as well (i.e. kp*(speed-target))
          // adds a constant -kp*target offset: at the app's speed of 80 that is
          // -800 PWM on top of the drive. That saturates the motor output, takes
          // away the authority the inner balance loop needs to stay upright, and
          // the robot falls over the moment it is asked to move.
          //
          // SPEED_FEEDBACK_SIGN flips the whole term if the robot drives the
          // wrong way for a given command (see robot_params.json).
          speed_pwm_output = RobotParams::SPEED_FEEDBACK_SIGN *
                              ((params.kp_speed * speed_filter) + (params.ki_speed * speed_integral));

          // The outer speed loop may never take the whole drive: the inner
          // balance loop always needs some authority to stay upright.
          speed_pwm_output = constrain(speed_pwm_output,
                                       -RobotParams::MAX_SPEED_PWM,
                                       RobotParams::MAX_SPEED_PWM);

          speed_output = speed_pwm_output; // Save for telemetry
      } else {
          speed_integral = 0.0f;
          speed_pwm_output = 0.0f;
          speed_output = 0.0f;
          accumulated_raw_speed = 0.0f;
      }
  }

  // Positive sign on kd_turn * gyro_z to create negative feedback (damping)
  turn_output = (float)target_turn + (params.kd_turn * gyro_z);

  // --- 1. Soft Deadband with Continuous External Force (Gyro) Bypass ---
  // Instead of a hard threshold, we dynamically blend the deadband out based on angular velocity.
  // This smoothly separates normal standing (low gyro) from sudden external forces (high gyro).
  if (params.dead_band_deg > 0.001f) {
      if (angle_error > -params.dead_band_deg && angle_error < params.dead_band_deg) {
          // Calculate how much to bypass the deadband (0.0 = fully apply deadband, 1.0 = raw error)
          // Normal sway is < 15 deg/s. A strong push spikes > 60 deg/s.
          float k_bypass = fabs(gyro_x) / RobotParams::GYRO_BYPASS_DPS;
          k_bypass = constrain(k_bypass, 0.0f, 1.0f);

          // Quadratic attenuation for the deadbanded portion
          float deadbanded_error = angle_error * (fabs(angle_error) / params.dead_band_deg);
          
          // Smoothly blend: if pushed hard, k_bypass approaches 1, reverting to raw angle_error instantly!
          angle_error = (deadbanded_error * (1.0f - k_bypass)) + (angle_error * k_bypass);
      }
  }

  // --- 2. Non-Linear Progressive P-Gain ---
  // Small tilt -> weak restoring force (1.0x). Large tilt -> exponentially stronger force.
  // Manufacturer does NOT use progressive gain. They rely solely on the massive 
  // Ki speed loop and constant Kp.
  float effective_kp = params.kp_balance;

  float balance_output = (effective_kp * angle_error) + (params.kd_balance * gyro_x);

  // 3. Superposition of Output PWMs (Parallel LQR)
  // [MANUFACTURER INSIGHT]: Speed PWM is added directly to Balance PWM, avoiding limits
  float pwm_l = balance_output + speed_pwm_output - turn_output;
  float pwm_r = balance_output + speed_pwm_output + turn_output;

  // 4. Saturation limit with Full 255 PWM Authority (No PWM Starving)
  out_left_pwm = constrain((int)pwm_l, -255, 255);
  out_right_pwm = constrain((int)pwm_r, -255, 255);
}

void PIDController::printTelemetry(Print &out, float current_angle, float ax, float ay, float az, float balance_pwm) {
    out.print(F("T| t:")); out.print(millis());
    out.print(F(" Ang:")); out.print(current_angle, 2);
    out.print(F(" V3:["));
    out.print(ax, 0); out.print(F(","));
    out.print(ay, 0); out.print(F(","));
    out.print(az, 0); out.print(F("]"));
    out.print(F(" u:")); out.print(balance_pwm, 2); // this actually includes speed_pwm!
    out.print(F(" spd:")); out.print(speed_output, 2);
    out.print(F(" sFilt:")); out.print(speed_filter, 2);
    out.print(F(" sInt:")); out.print(speed_integral, 2);
    out.print(F(" Tu:")); out.println(turn_output, 2);
}

void PIDController::startAutoTune() {
    at_active = true;
    at_relay_amp = 150.0f; // Safe PWM amplitude for limit cycle
    at_max_angle = 0.0f;
    at_min_angle = 0.0f;
    at_last_cross_time = 0;
    at_period_sum = 0.0f;
    at_amp_sum = 0.0f;
    at_cycles = 0;
    at_last_sign = false;
    out().println(F("[AUTOTUNE] Started Relay Feedback Auto-Tuning..."));
}

bool PIDController::runAutoTune(float current_angle, int &out_pwm, PIDParameters &out_params) {
    if (!at_active) return true;

    float error = current_angle - params.target_angle;
    bool sign = (error > 0.0f);

    if (error > at_max_angle) at_max_angle = error;
    if (error < at_min_angle) at_min_angle = error;

    if (sign != at_last_sign) {
        unsigned long now = millis();
        if (at_last_cross_time > 0) {
            float half_period = (float)(now - at_last_cross_time) / 1000.0f;
            float amp = (sign) ? -at_min_angle : at_max_angle;

            if (amp > 1.0f && half_period > 0.05f) {
                at_period_sum += (half_period * 2.0f);
                at_amp_sum += amp;
                at_cycles++;
            }
        }
        at_last_cross_time = now;
        at_last_sign = sign;
        at_max_angle = 0.0f;
        at_min_angle = 0.0f;
    }

    out_pwm = sign ? (int)at_relay_amp : (int)-at_relay_amp;

    if (at_cycles >= 4) {
        float Tu = at_period_sum / (float)at_cycles;
        float a = at_amp_sum / (float)at_cycles;
        float Ku = (4.0f * at_relay_amp) / (M_PI * a);

        float new_kp = 0.6f * Ku;
        float new_kd = new_kp * (Tu / 8.0f);

        out_params = params;
        out_params.kp_balance = new_kp;
        out_params.kd_balance = new_kd;
        
        at_active = false;
        return true;
    }

    return false;
}



