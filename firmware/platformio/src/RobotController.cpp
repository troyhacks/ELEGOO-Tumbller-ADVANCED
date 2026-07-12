#include "RobotController.h"
#include <EEPROM.h>/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: FSM Execution & 200Hz Loop Engine Implementation
 * Rationale: 
 *   - Safety Tilt Cutoff: Automatically stops motors if tilt angle exceeds +/- 25 degrees.
 *   - Battery Protection: Halts drive logic if voltage drops below 7.0V threshold.
 */

AutoCalibrator::AutoCalibrator() {
    reset();
}

void AutoCalibrator::reset() {
    for (int i = 0; i < BUF_SIZE; i++) {
        hist_x[i] = 0;
        hist_y[i] = 0;
        hist_z[i] = 0;
    }
    idx = 0;
    count = 0;
    is_ready = false;
    stable_start_time = 0;
    best_offset_deg = 0;
    min_variance = 99999.0f;
    min_range    = 99999.0f;
    filtered_variance = 99999.0f;
}

bool AutoCalibrator::feed(float ax, float ay, float az, float &out_upright_offset_deg, bool &out_is_ready) {
    hist_x[idx] = ax;
    hist_y[idx] = ay;
    hist_z[idx] = az;
    idx = (idx + 1) % BUF_SIZE;
    if (count < BUF_SIZE) count++;

    if (count < BUF_SIZE) {
        out_is_ready = false;
        return false;
    }

    // 1. 3D Vector Magnitude Check (1.0g Norm Validation)
    float mag_sq = ax * ax + ay * ay + az * az;
    bool is_static_1g = (mag_sq >= 1.0e8f && mag_sq <= 5.0e8f); 

    // 2. Average 3D Vector Components over buffer
    float sum_x = 0, sum_y = 0, sum_z = 0;
    for (int i = 0; i < BUF_SIZE; i++) {
        sum_x += hist_x[i];
        sum_y += hist_y[i];
        sum_z += hist_z[i];
    }
    float mx = sum_x / BUF_SIZE;
    float my = sum_y / BUF_SIZE;
    float mz = sum_z / BUF_SIZE;

    // [TRUE 3D VECTOR ARITHMETIC]
    // Calculate Pitch angle considering X-axis (Roll) tilt to prevent 2D projection errors.
    float mz_sign = (mz < 0.0f) ? -1.0f : 1.0f;
    float raw_angle = atan2(my, mz_sign * sqrt(mx * mx + mz * mz)) * (180.0f / M_PI);

    // [CALIBRATION POSTURE INFERENCE]
    // ONLY Inverted posture (flat top on ground) is mathematically sound:
    //   mz ??-16384 when inverted, raw_angle ??짹180째
    //   deviation = raw_angle - (짹180째) = exact upright balance offset, NO magic constants.
    //
    // Resting-Forward/Backward calibration is REMOVED.
    //   Reason: bumper contact angle is geometry-dependent and cannot be derived
    //   from the 3D gravity vector alone ??any hardcoded resting angle (e.g. 19.5f)
    //   introduces systematic error proportional to the geometry mismatch.
    bool valid_posture = (mz < -12000.0f);
    float deviation = 0.0f;

    if (valid_posture) {
        deviation = (raw_angle > 0.0f) ? (raw_angle - 180.0f) : (raw_angle + 180.0f);
    }

    float current_offset_deg = deviation;

    // 4. True variance + range of 3D-derived Pitch angles in buffer
    float sum_sq_diff = 0;
    float max_a = -999.0f, min_a = 999.0f;
    for (int i = 0; i < BUF_SIZE; i++) {
        float i_mz_sign = (hist_z[i] < 0.0f) ? -1.0f : 1.0f;
        float i_angle = atan2(hist_y[i], i_mz_sign * sqrt(hist_x[i]*hist_x[i] + hist_z[i]*hist_z[i])) * (180.0f / M_PI);
        float diff = i_angle - raw_angle;
        if (diff >  180.0f) diff -= 360.0f;
        if (diff < -180.0f) diff += 360.0f;
        sum_sq_diff += (diff * diff);
        // Track range (max - min) in the buffer
        float abs_a = raw_angle + diff;
        if (abs_a > max_a) max_a = abs_a;
        if (abs_a < min_a) min_a = abs_a;
    }
    float instant_variance = (sum_sq_diff / BUF_SIZE);
    float instant_range    = (max_a - min_a);  // deg

    // EMA Filter on variance
    if (filtered_variance > 50000.0f || !valid_posture) {
        filtered_variance = instant_variance;
    } else {
        filtered_variance = filtered_variance * 0.92f + instant_variance * 0.08f;
    }

    if (!is_ready) {
        // Wait for smooth stability (filtered_variance < 5.0) for 5.0s
        if (filtered_variance < 5.0f && is_static_1g && valid_posture) {
            if (stable_start_time == 0) stable_start_time = millis();
            else if (millis() - stable_start_time > 5000) {
                is_ready = true;
                min_variance = filtered_variance;
                best_offset_deg = current_offset_deg;
            }
        } else {
            if (stable_start_time > 0 && millis() - stable_start_time > 200) {
                stable_start_time += 200;
            } else {
                stable_start_time = 0;
            }
        }
    } else {
        // [MIN-VARIANCE TRACKING] Track tightest sample cluster using instant (no-lag)
        // compound stability score = variance * range (both must be minimal).
        // Only update within strongly-inverted zone (mz < -14000) to prevent
        // EMA-lag-driven boundary drift when robot is being slowly lifted.
        bool is_strongly_inverted = (mz < -14000.0f);
        float compound_score = instant_variance * instant_range;
        float min_compound   = min_variance * min_range;
        if (compound_score < min_compound && valid_posture && is_strongly_inverted) {
            min_variance = instant_variance;
            min_range    = instant_range;
            best_offset_deg = current_offset_deg;
        }

        // Commit best captured offset when motion or posture breaks
        if (filtered_variance > 20.0f || !is_static_1g || !valid_posture) {
            out_upright_offset_deg = best_offset_deg;
            reset();
            out_is_ready = false;
            return true;
        }
    }

    out_is_ready = is_ready;
    return false;
}

RobotController::RobotController()
    : motion_mode(MODE_STANDBY), function_mode(FUNC_IDLE),
      last_control_micros(0), target_speed(0), target_turn(0),
      boot_kickup_pending(true), boot_kickup_timer_ms(0),
      last_left_pwm(0), last_right_pwm(0) {}

void RobotController::begin() {
    sensors.begin();
    motors.begin();

    Serial.println(F("=========================================="));
    Serial.println(F(" ELEGOO Tumbller V1.1 Balancing Robot Init"));
    Serial.println(F("=========================================="));

    uint32_t magic = 0;
    EEPROM.get(0, magic);
    if (magic == 0xA1B2C3D4) {
        float saved_offset;
        EEPROM.get(4, saved_offset);
        if (saved_offset >= -10.0f && saved_offset <= 10.0f) {
            pid_params.target_angle = saved_offset;
            Serial.print(F("[EEPROM] Loaded Calibrated Offset: "));
            Serial.println(saved_offset);
        }
    } else {
        Serial.println(F("[EEPROM] No saved calibration. Using default."));
    }

    if (!imu.begin()) {
        Serial.println(F("[SYSTEM ERROR] IMU Init Failed -> HALT (Red LED)"));
        sensors.setRGBColor(255, 0, 0); // Warning Red
        while (1) { 
            delay(500); 
            sensors.setRGBColor(255, 0, 0);
            delay(500);
            sensors.setRGBOff();
        }
    }

    float v = sensors.updateBatteryVoltage();
    Serial.print(F("[POWER] Battery Voltage: "));
    Serial.print(v);
    Serial.println(F(" V"));

    sensors.setRGBColor(0, 255, 0); // Green OK
    delay(500);
    sensors.setRGBOff();

    printHelpBanner();
    Serial.println(F("[SYSTEM] Ready. Rest robot steady to calibrate zero."));

    // Start in STANDBY. If robot is tilted, safetyCheck() on the first tick 
    // will immediately detect it and cleanly transition to MODE_STOP (turning the LED Red).
    motion_mode = MODE_STANDBY; 
    boot_kickup_timer_ms = millis();
    last_control_micros = micros();
}

void RobotController::printHelpBanner() {
    Serial.println(F("\n=============================================="));
    Serial.println(F("       TUMBLLER V1.1 KEYBOARD COMMAND MAP     "));
    Serial.println(F("=============================================="));
    Serial.println(F("  's' : Stop / Standby Mode"));
    Serial.println(F("  'd' : High-Speed Driving Test Sequence"));
    Serial.println(F("  'f' : Drive Forward (+40 speed)"));
    Serial.println(F("  'b' : Drive Backward (-40 speed)"));
    Serial.println(F("  'l' : Turn Left (+50 turn)"));
    Serial.println(F("  'i' : Turn Right (-50 turn)"));
    Serial.println(F("  '+' : Fine-Tune Zero Angle Offset (+0.1 deg, Saved to EEPROM)"));
    Serial.println(F("  '-' : Fine-Tune Zero Angle Offset (-0.1 deg, Saved to EEPROM)"));
    Serial.println(F("  'r' : RESET EEPROM Calibration to Default (-0.8 deg)"));
    Serial.println(F("  'c' : Run Manual Upright Zero Angle Calibration"));
    Serial.println(F("  't' : Toggle Speed Control Loop (Air zero testing)"));
    Serial.println(F("  'a' : Start Relay Auto-Tuning"));
    Serial.println(F("  'm' : Run Motor System Identification (Hold in air!)"));
    Serial.println(F("  'h'/'?': Display this Keyboard Command Guide"));
    Serial.println(F("==============================================\n"));
}


void RobotController::update() {
    unsigned long now_micros = micros();
    
    // 5ms (5000us) -> 200Hz Loop Timing
    if (now_micros - last_control_micros >= RobotParams::CONTROL_LOOP_MICROS) {
        float dt = (float)(now_micros - last_control_micros) * 0.000001f;
        last_control_micros = now_micros;

        // 1. Update IMU Complementary Filter
        imu.update(dt);
        float current_angle = imu.getAngle();
        float gyro_x = imu.getGyroX();
        float gyro_z = imu.getGyroZ();

        // [AUTO-CALIBRATOR DISABLED] 
        // Accelerometer Z/Y axis bias causes the inverted zero point to be inherently
        // different from the upright zero point. An inverted calibration will always
        // introduce an error when flipped upright. 
        // Calibration must be done using the 'c' command while perfectly upright.
        /*
        if (calibrator.feed((float)imu.getRawAX(), (float)imu.getRawAY(), (float)imu.getRawAZ(), upright_offset_deg, is_ready)) {
            float safe_target = constrain(upright_offset_deg, -10.0f, 10.0f);
            pid_params.target_angle = safe_target;
            pid.setParams(pid_params);
            pid.reset();
            uint32_t magic = 0xA1B2C3D4;
            EEPROM.put(0, magic);
            EEPROM.put(4, safe_target);
            sensors.setRGBColor(0, 255, 0); // Flash Green on commit
            Serial.print(F("[3D-CALIB] Saved Universal Offset to EEPROM: "));
            Serial.print(safe_target);
            Serial.println(F(" deg"));
            motion_mode = MODE_STOP;
        }

        if (is_ready && motion_mode != MODE_CALIBRATING) {
            motion_mode = MODE_CALIBRATING;
            motors.stop();
            pid.reset();
            sensors.setRGBColor(255, 0, 255); // Solid Magenta
            Serial.println(F("[AUTO-CALIB] Stable posture detected. Turn/Move robot to lock inferred offset..."));
        } else if (!is_ready && motion_mode == MODE_CALIBRATING) {
            motion_mode = MODE_STOP;
            sensors.setRGBOff();
        }
        */

        // 2. Battery & Safety Tilt Check
        sensors.updateBatteryVoltage();
        safetyCheck(current_angle);

        // --- BOOT AUTO-KICKUP SEQUENCE ---
        // Wait 1.5s after boot to let IMU settle, then if voltage is fine, kickup
        if (boot_kickup_pending && (millis() - boot_kickup_timer_ms > RobotParams::BOOT_KICKUP_DELAY_MS)) {
            boot_kickup_pending = false; // Only trigger once
            if (!sensors.isLowBattery() && motion_mode == MODE_STOP) {
                if (current_angle > 15.0f || current_angle < -15.0f) {
                    Serial.println(F("[BOOT] Auto-Kickup initiated."));
                    handleCommand('5'); // Trigger kickup
                }
            }
        }

        // 3. Encoder Fetch
        int32_t enc_left = 0, enc_right = 0;
        motors.getAndResetEncoderCounts(enc_left, enc_right);
        
        // --- CRITICAL DIRECTION FIX ---
        // Manufacturer explicitly negates encoder counts based on PWM direction,
        // because the physical encoders only count edges (always positive).
        if (last_left_pwm < 0) enc_left = -enc_left;
        if (last_right_pwm < 0) enc_right = -enc_right;

        // 4. Mode FSM & High-Level Intelligence
        updateFSM();

        // 5. Cascade PID Execution
        if (motion_mode == MODE_AUTOTUNE) {
            int auto_pwm = 0;
            if (pid.runAutoTune(current_angle, auto_pwm, pid_params)) {
                // AutoTune finished!
                motion_mode = MODE_STANDBY;
                sensors.setRGBColor(0, 255, 0); // Green to indicate success
                pid.setParams(pid_params); // Apply the new params
            } else {
                sensors.setRGBColor(0, 0, 255); // Blue while tuning
            }
            motors.setSpeeds(auto_pwm, auto_pwm);
        } else if (motion_mode == MODE_SYSID) {
            // Open-loop System Identification (1.5 Sine Cycles: 0 -> +255 -> 0 -> -255 -> 0 -> +255 -> 0 over 3 seconds)
            unsigned long elapsed = millis() - drive_test_start_ms;
            int test_pwm = 0;
            
            if (elapsed < 3000) {
                test_pwm = (int)(255.0f * sin(3.0f * M_PI * ((float)elapsed / 3000.0f)));
                sensors.setRGBColor(abs(test_pwm), 0, 255 - abs(test_pwm));
            } else {
                motion_mode = MODE_STANDBY;
                test_pwm = 0;
                sensors.setRGBOff();
                Serial.println(F("[SYSID] Complete. Returned to Standby."));
            }
            
            last_left_pwm = test_pwm;
            last_right_pwm = test_pwm;
            motors.setSpeeds(test_pwm, test_pwm);
            
            // High-speed telemetry (100Hz)
            static unsigned long last_sysid_telemetry = 0;
            if (now_micros - last_sysid_telemetry >= 10000UL) {
                last_sysid_telemetry = now_micros;
                Serial.print(F("SYSID|t:"));
                Serial.print(elapsed);
                Serial.print(F(",u:"));
                Serial.print(test_pwm);
                Serial.print(F(",el:"));
                Serial.print(enc_left);
                Serial.print(F(",er:"));
                Serial.println(enc_right);
            }
        } else if (motion_mode != MODE_STOP && motion_mode != MODE_CALIBRATING) {
            // --- Voltage-Aware Gain Compensation ---
            // Motor torque ??V_bat at constant PWM duty. To keep effective loop gain
            // (Kp * Kt(V)) constant, scale Kp/Kd inversely with battery voltage.
            float v_bat = sensors.getBatteryVoltage();
            if (v_bat < RobotParams::V_MIN_VOLTS) v_bat = RobotParams::V_MIN_VOLTS;
            if (v_bat > RobotParams::V_MAX_VOLTS) v_bat = RobotParams::V_MAX_VOLTS;
            float v_ratio = RobotParams::V_REF_VOLTS / v_bat;
            pid_params.kp_balance = RobotParams::KP_BALANCE * v_ratio;
            pid_params.kd_balance = RobotParams::KD_BALANCE * v_ratio;
            pid.setParams(pid_params);

            int left_pwm = 0, right_pwm = 0;
            pid.compute(current_angle, gyro_x, gyro_z, 
                        enc_left, enc_right, 
                        target_speed, target_turn, 
                        left_pwm, right_pwm);
            
            last_left_pwm = left_pwm;
            last_right_pwm = right_pwm;
            
            motors.setSpeeds(left_pwm, right_pwm);

            // ---- Telemetry Output (10Hz) ----
            static unsigned long last_telemetry_micros = 0;
            if (now_micros - last_telemetry_micros >= RobotParams::TELEMETRY_INTERVAL_MICROS) { // 100ms
                last_telemetry_micros = now_micros;
                pid.printTelemetry(current_angle, 
                                   (float)imu.getRawAX(), 
                                   (float)imu.getRawAY(), 
                                   (float)imu.getRawAZ(), 
                                   (float)(left_pwm + right_pwm) * 0.5f);
            }

        } else {
            motors.stop();
            pid.reset();
        }
    }
}

void RobotController::safetyCheck(float angle) {
    if (motion_mode == MODE_CALIBRATING || motion_mode == MODE_AUTOTUNE || motion_mode == MODE_KICKUP || motion_mode == MODE_SYSID) {
        return; // Do not interfere during active calibration, autotuning, kick-up self-standing, or motor SysId
    }

    // [INVERTED DETECTION] Raw AZ < -10000 means robot is physically upside-down.
    // Complementary filter angle wraps through 짹180째 boundary during flip and may
    // report a small angle (~짹12째) even when inverted ??recovery would falsely trigger.
    // We bypass the filter entirely and use raw hardware signal here.
    bool is_physically_inverted = (imu.getRawAZ() < -10000);

    bool low_bat = sensors.isLowBattery();
    bool tilt_over = (angle > 25.0f || angle < -25.0f) || is_physically_inverted;

    // 1. Shutdown if low battery, tilted, or physically inverted
    if (low_bat || tilt_over) {
        if (motion_mode != MODE_STOP) {
            motion_mode = MODE_STOP;
            motors.stop();
            pid.reset();
            sensors.setRGBColor(255, 0, 0); // Warning Red
            
            Serial.print(F("[SAFETY STOP] Reason: "));
            if (low_bat) {
                Serial.print(F("Low Battery ("));
                Serial.print(sensors.getBatteryVoltage());
                Serial.print(F("V) "));
            }
            if (is_physically_inverted) {
                Serial.print(F("Inverted (raw AZ="));
                Serial.print(imu.getRawAZ());
                Serial.print(F(")"));
            } else if (tilt_over) {
                Serial.print(F("Tilt Angle Exceeded ("));
                Serial.print(angle);
                Serial.print(F(" deg)"));
            }
            Serial.println();
        }
    } 
    // 2. Auto-recover ONLY when filter angle is in safe zone AND robot is not physically inverted
    else if (motion_mode == MODE_STOP && !low_bat && !is_physically_inverted
             && angle >= -15.0f && angle <= 15.0f) {
        motion_mode = MODE_STANDBY;
        pid.reset();
        sensors.setRGBOff();
        Serial.println(F("[SAFETY] Robot Recovered to Balance Zone. Resuming Control."));
    }
}


void RobotController::updateFSM() {
    bool left_obstacle = false, right_obstacle = false;
    sensors.updateIRBarrier(left_obstacle, right_obstacle);
    float distance_cm = sensors.measureDistanceCM();

    switch (function_mode) {
        case FUNC_OBSTACLE_AVOIDANCE:
            if (distance_cm < 20.0f || left_obstacle || right_obstacle) {
                target_speed = -10;
                target_turn = (left_obstacle && !right_obstacle) ? -40 : 40;
                sensors.setRGBColor(255, 255, 0); // Yellow
            } else {
                target_speed = 30;
                target_turn = 0;
                sensors.setRGBColor(0, 255, 255); // Cyan
            }
            break;

        case FUNC_FOLLOW_MODE:
            if (distance_cm > 10.0f && distance_cm < 40.0f) {
                target_speed = 25;
                sensors.setRGBColor(0, 255, 0); // Green
            } else if (left_obstacle) {
                target_turn = -30;
            } else if (right_obstacle) {
                target_turn = 30;
            } else {
                target_speed = 0;
                target_turn = 0;
            }
            break;

        case FUNC_BLUETOOTH:
            // Controlled via target_speed & target_turn in handleCommand
            break;

        case FUNC_DRIVE_TEST: {
            unsigned long elapsed = millis() - drive_test_start_ms;
            
            // Step 0: Initial balance pause for 1.5s
            if (drive_test_step == 0) {
                target_speed = 0; target_turn = 0;
                sensors.setRGBColor(0, 0, 255); // Blue: Balancing
                if (elapsed > 1500) { 
                    drive_test_step = 1; 
                    drive_test_start_ms = millis(); 
                    Serial.println(F("[DRIVE TEST] Step 1: High-Speed Forward (+35)")); 
                }
            }
            // Step 1: High-Speed Forward (+30 speed) for 1.2s
            else if (drive_test_step == 1) {
                target_speed = 35; target_turn = 0;
                sensors.setRGBColor(0, 255, 0); // Green: Forward
                if (elapsed > 1200) { 
                    drive_test_step = 2; 
                    drive_test_start_ms = millis(); 
                }
            }
            // Step 2: Pause/Stabilize for 1.0s
            else if (drive_test_step == 2) {
                target_speed = 0; target_turn = 0;
                sensors.setRGBColor(0, 0, 255); // Blue: Pause
                if (elapsed > 1000) { 
                    drive_test_step = 3; 
                    drive_test_start_ms = millis(); 
                    Serial.println(F("[DRIVE TEST] Step 2: High-Speed Backward (-35)")); 
                }
            }
            // Step 3: High-Speed Backward (-35 speed) for 1.2s
            else if (drive_test_step == 3) {
                target_speed = -35; target_turn = 0;
                sensors.setRGBColor(255, 128, 0); // Orange: Backward
                if (elapsed > 1200) { 
                    drive_test_step = 4; 
                    drive_test_start_ms = millis(); 
                }
            }
            // Step 4: Pause/Stabilize for 1.0s
            else if (drive_test_step == 4) {
                target_speed = 0; target_turn = 0;
                sensors.setRGBColor(0, 0, 255); // Blue: Pause
                if (elapsed > 1000) { 
                    drive_test_step = 5; 
                    drive_test_start_ms = millis(); 
                    Serial.println(F("[DRIVE TEST] Step 3: High-Speed Left Turn (+35)")); 
                }
            }
            // Step 5: High-Speed Left Turn (+30 turn) for 1.0s
            else if (drive_test_step == 5) {
                target_speed = 0; target_turn = 35;
                sensors.setRGBColor(255, 0, 255); // Magenta: Left
                if (elapsed > 1000) { 
                    drive_test_step = 6; 
                    drive_test_start_ms = millis(); 
                    Serial.println(F("[DRIVE TEST] Step 4: High-Speed Right Turn (-35)")); 
                }
            }
            // Step 6: High-Speed Right Turn (-35 turn) for 1.0s
            else if (drive_test_step == 6) {
                target_speed = 0; target_turn = -35;
                sensors.setRGBColor(0, 255, 255); // Cyan: Right
                if (elapsed > 1000) { 
                    drive_test_step = 7; 
                    drive_test_start_ms = millis(); 
                }
            }
            // Step 7: Sequence Complete -> Back to Standby
            else {
                target_speed = 0; target_turn = 0;
                function_mode = FUNC_IDLE;
                sensors.setRGBOff();
                Serial.println(F("[DRIVE TEST] Driving Sequence Complete! Returned to Standby."));
            }
            break;
        }

        case FUNC_IDLE:
        default:
            switch(motion_mode) {
                case MODE_KICKUP:
                    // Brute-force self-standing timeout. 
                    // Wait up to 1.5s for the robot to whip upward.
                    if (millis() - drive_test_start_ms > 1500) {
                        float current_angle = imu.getAngle();
                        // If upright (-22 to +22 degrees), transition to balancing
                        if (current_angle >= -22.0f && current_angle <= 22.0f) {
                            motion_mode = MODE_TRANSIENT; 
                            drive_test_start_ms = millis(); // Re-use as transient timer
                            
                            // Keep speed loop OFF during transient to let PD stabilize chassis swing
                            pid.reset(); 
                            
                            sensors.setRGBColor(0, 0, 255); // Blue for settling
                            Serial.println(F("[KICKUP] Chassis caught. Settling momentum..."));
                        } else {
                            motion_mode = MODE_STOP; // Failed
                            
                            // Reset params anyway
                            pid_params.speed_loop_enabled = true;
                            pid.setParams(pid_params);
                            
                            sensors.setRGBColor(255, 0, 0); // Red
                            Serial.println(F("[KICKUP] Failed to stand up. Stopping."));
                        }
                    }
                    break;
                    
                case MODE_TRANSIENT:
                    // Wait 500ms for PD controller to kill the pendulum swing
                    if (millis() - drive_test_start_ms > 500) {
                        motion_mode = MODE_STANDBY;
                        
                        // Re-enable speed loop and clear any residual state
                        pid_params.speed_loop_enabled = true;
                        pid.setParams(pid_params);
                        pid.reset(); 
                        
                        sensors.setRGBColor(0, 255, 0); // Green
                        Serial.println(F("[KICKUP] Settled. Speed loop engaged."));
                    }
                    break;
            }
            break;
    }
}

void RobotController::handleCommand(char cmd) {
    switch (cmd) {
        case 's': // Stop / Standby
            motion_mode = MODE_STANDBY;
            function_mode = FUNC_IDLE;
            target_speed = 0;
            target_turn = 0;
            sensors.setRGBOff();
            break;
        case '5': // Self-Standing Kick-up (Demo feature)
            if (motion_mode == MODE_STOP) {
                motion_mode = MODE_KICKUP;
                function_mode = FUNC_IDLE;
                drive_test_start_ms = millis();
                pid.reset(); // Clear old integrals before violent kick
                
                // CRITICAL: Disable speed PI loop during kickup!
                // Otherwise, the massive wheel spin will cause integral windup and ruin the post-kickup balance.
                pid_params.speed_loop_enabled = false; 
                pid.setParams(pid_params);
                
                sensors.setRGBColor(255, 255, 255); // White flash
                Serial.println(F("[KICKUP] Initiating violent pitch recovery..."));
            }
            break;
        case 'm': // Motor System Identification (Sine Sweep)
            if (motion_mode == MODE_STANDBY || motion_mode == MODE_STOP) {
                motion_mode = MODE_SYSID;
                function_mode = FUNC_IDLE;
                drive_test_start_ms = millis();
                pid.reset();
                Serial.println(F("[SYSID] Initiating Motor System Identification (Sine Sweep)..."));
                Serial.println(F("[SYSID] HOLD THE ROBOT IN THE AIR!"));
            }
            break;
        case 'd': // Gentle Driving Test Sequence
            function_mode = FUNC_DRIVE_TEST;
            motion_mode = MODE_STANDBY;
            drive_test_step = 0;
            drive_test_start_ms = millis();
            Serial.println(F("[DRIVE TEST] Initiated Gentle Driving Sequence Test ('d')..."));
            break;
        case 'f': // Forward
            motion_mode = MODE_FORWARD;
            target_speed = 40;
            target_turn = 0;
            break;
        case 'b': // Backward
            motion_mode = MODE_BACKWARD;
            target_speed = -40;
            target_turn = 0;
            break;
        case 'l': // Turn Left
            motion_mode = MODE_TURN_LEFT;
            target_speed = 0;
            target_turn = 50;
            break;
        case 'i': // Turn Right
            motion_mode = MODE_TURN_RIGHT;
            target_speed = 0;
            target_turn = -50;
            break;
        case '1': // Mode 1: Follow Mode
            function_mode = FUNC_FOLLOW_MODE;
            break;
        case '2': // Mode 2: Obstacle Avoidance Mode
            function_mode = FUNC_OBSTACLE_AVOIDANCE;
            break;
        case 'c': // Calibrate Zero Offset on demand
            motion_mode = MODE_CALIBRATING;
            motors.stop();
            pid.reset();
            sensors.setRGBColor(255, 0, 255); // Solid Magenta
            Serial.println(F("[CALIB] Manual Calibration Triggered. Keep Robot Still for 1 second..."));
            delay(1000);
            {
                float sum_angle = 0.0f;
                for (int i = 0; i < 50; i++) {
                    imu.update(0.005f);
                    sum_angle += imu.getAngle();
                    delay(5);
                }
                float new_target = sum_angle / 50.0f;
                new_target = constrain(new_target, -10.0f, 10.0f);
                
                pid_params.target_angle = new_target;
                pid.setParams(pid_params);
                EEPROM.put(4, new_target);
                uint32_t magic = 0xA1B2C3D4;
                EEPROM.put(0, magic);

                sensors.setRGBColor(0, 255, 0); // Green Flash OK
                Serial.print(F("[CALIB] New Upright Target Saved: "));
                Serial.println(new_target);
                delay(300);
            }
            motion_mode = MODE_STOP;
            break;
        case '+': // Increase zero offset (tilt backward)
            pid_params.target_angle += 0.1f;
            pid_params.target_angle = constrain(pid_params.target_angle, -10.0f, 10.0f);
            pid.setParams(pid_params);
            EEPROM.put(4, pid_params.target_angle);
            { uint32_t magic = 0xA1B2C3D4; EEPROM.put(0, magic); }
            Serial.print(F("[CALIB] Target Angle Offset (+0.5 -> Saved to EEPROM): "));
            Serial.println(pid_params.target_angle);
            break;
        case '-': // Decrease zero offset (tilt forward)
            pid_params.target_angle -= 0.1f;
            pid_params.target_angle = constrain(pid_params.target_angle, -10.0f, 10.0f);
            pid.setParams(pid_params);
            EEPROM.put(4, pid_params.target_angle);
            { uint32_t magic = 0xA1B2C3D4; EEPROM.put(0, magic); }
            Serial.print(F("[CALIB] Target Angle Offset (-0.5 -> Saved to EEPROM): "));
            Serial.println(pid_params.target_angle);
            break;
        case 'r': // Reset EEPROM calibration to firmware default
            pid_params.target_angle = RobotParams::TARGET_ANGLE_DEG;
            pid.setParams(pid_params);
            { uint32_t invalid_magic = 0xFFFFFFFF; EEPROM.put(0, invalid_magic); }
            Serial.print(F("[EEPROM] Reset to Firmware Default ("));
            Serial.print(RobotParams::TARGET_ANGLE_DEG);
            Serial.println(F(" deg) Successful!"));
            break;
        case 't': // Toggle speed loop for true zero-point air testing
            pid_params.speed_loop_enabled = !pid_params.speed_loop_enabled;
            pid.setParams(pid_params);
            Serial.print(F("[TEST] Speed Loop Enabled: "));
            Serial.println(pid_params.speed_loop_enabled);
            break;
        case 'a': // Start Relay Auto-Tuning
            if (motion_mode != MODE_AUTOTUNE) {
                motion_mode = MODE_AUTOTUNE;
                motors.stop();
                pid.reset();
                pid.startAutoTune();
            }
            break;
        case 'h':
        case '?': // Print Help Banner
            printHelpBanner();
            break;
        default:
            break;
    }
}



