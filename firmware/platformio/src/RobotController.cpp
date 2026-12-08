#include "RobotController.h"
#include <EEPROM.h>

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: FSM Execution & 200Hz Loop Engine Implementation
 * Rationale:
 *   - Safety Tilt Cutoff: Automatically stops motors if tilt angle exceeds +/- 25 degrees.
 *   - Battery Protection: Halts drive logic if voltage drops below 7.0V threshold.
 */

// ---------------------------------------------------------------------------
// EEPROM layout
// ---------------------------------------------------------------------------
//  0..3   magic (0xA1B2C3D4) -> the zero-angle block below is valid
//  4..7   float  target_angle (deg)
//  8..11  magic (0x5A5A1234) -> the tuned-gain block below is valid
// 12..15  float  tuned_kp_balance
// 16..19  float  tuned_kd_balance
//
// The two blocks carry independent magic values so that extending the layout
// never invalidates a calibration the user has already stored.
// ---------------------------------------------------------------------------
static const uint32_t EEPROM_MAGIC_ANGLE = 0xA1B2C3D4UL;
static const uint32_t EEPROM_MAGIC_GAINS = 0x5A5A1234UL;
static const int EEPROM_ADDR_ANGLE_MAGIC = 0;
static const int EEPROM_ADDR_ANGLE_VALUE = 4;
static const int EEPROM_ADDR_GAINS_MAGIC = 8;
static const int EEPROM_ADDR_GAINS_KP    = 12;
static const int EEPROM_ADDR_GAINS_KD    = 16;

RobotController::RobotController()
    : motion_mode(MODE_STANDBY), function_mode(FUNC_IDLE),
      last_control_micros(0), target_speed(0), target_turn(0),
      boot_kickup_pending(true), boot_kickup_timer_ms(0),
      backup_duration_ms(0),
      banner_pending(false), telemetry_interval_us(RobotParams::TELEMETRY_INTERVAL_MICROS),
      last_left_pwm(0), last_right_pwm(0),
      tuned_kp_balance(RobotParams::KP_BALANCE),
      tuned_kd_balance(RobotParams::KD_BALANCE) {}

void RobotController::begin() {
    sensors.begin();
    motors.begin();
    out().begin();

    // Keep the telemetry inside the link's capacity. A telemetry line is
    // roughly 90 bytes; with 8N1 framing that is 10 bits per byte, so at
    // 9600 baud a single line already needs ~95ms just to shift out. The
    // interval is therefore stretched to keep the link below half load -
    // otherwise the output queue would overflow and frames would be lost.
    {
        const unsigned long line_bytes = 96;
        const unsigned long bits_per_byte = 10; // 8N1
        unsigned long line_time_us = (line_bytes * bits_per_byte * 1000000UL) / SERIAL_BAUD;
        telemetry_interval_us = RobotParams::TELEMETRY_INTERVAL_MICROS;
        if (telemetry_interval_us < line_time_us * 2) {
            telemetry_interval_us = line_time_us * 2;
        }
    }

    out().println(F("=========================================="));
    out().println(F(" ELEGOO Tumbller V1.1 Balancing Robot Init"));
    out().println(F("=========================================="));

    uint32_t magic = 0;
    EEPROM.get(EEPROM_ADDR_ANGLE_MAGIC, magic);
    if (magic == EEPROM_MAGIC_ANGLE) {
        float saved_offset;
        EEPROM.get(EEPROM_ADDR_ANGLE_VALUE, saved_offset);
        if (saved_offset >= -10.0f && saved_offset <= 10.0f) {
            pid_params.target_angle = saved_offset;
            out().print(F("[EEPROM] Loaded Calibrated Offset: "));
            out().println(saved_offset);
        }
    } else {
        out().println(F("[EEPROM] No saved calibration. Using default."));
    }

    // [C6] Restore tuned balance gains (if a previous auto-tune stored them).
    uint32_t gains_magic = 0;
    EEPROM.get(EEPROM_ADDR_GAINS_MAGIC, gains_magic);
    if (gains_magic == EEPROM_MAGIC_GAINS) {
        float saved_kp = 0.0f, saved_kd = 0.0f;
        EEPROM.get(EEPROM_ADDR_GAINS_KP, saved_kp);
        EEPROM.get(EEPROM_ADDR_GAINS_KD, saved_kd);
        if (saved_kp > 0.0f && saved_kp < 500.0f && saved_kd >= 0.0f && saved_kd < 100.0f) {
            tuned_kp_balance = saved_kp;
            tuned_kd_balance = saved_kd;
            out().print(F("[EEPROM] Loaded Tuned Gains Kp="));
            out().print(saved_kp);
            out().print(F(" Kd="));
            out().println(saved_kd);
        }
    }

    // Flush the start-up banner so it appears before the IMU messages
    // (which print directly during their own initialisation).
    out().flushBlocking();

    if (!imu.begin()) {
        out().println(F("[SYSTEM ERROR] IMU Init Failed -> HALT (Red LED)"));
        sensors.setRGBColor(255, 0, 0); // Warning Red
        while (1) { 
            delay(500); 
            sensors.setRGBColor(255, 0, 0);
            delay(500);
            sensors.setRGBOff();
        }
    }

    float v = sensors.updateBatteryVoltage();
    out().print(F("[POWER] Battery Voltage: "));
    out().print(v);
    out().println(F(" V"));

    sensors.setRGBColor(0, 255, 0); // Green OK
    delay(500);
    sensors.setRGBOff();

    printHelpBanner();
    out().println(F("[SYSTEM] Ready. Rest robot steady to calibrate zero."));

    // Start in STANDBY. If robot is tilted, safetyCheck() on the first tick 
    // will immediately detect it and cleanly transition to MODE_STOP (turning the LED Red).
    motion_mode = MODE_STANDBY; 
    boot_kickup_timer_ms = millis();
    last_control_micros = micros();
}

// The help banner is ~1.2 kB of text. Transmitted straight to the UART it
// would stall the control loop for over a second at 9600 baud, so it is
// emitted progressively through the non-blocking transport instead.
static const char BANNER_TEXT[] PROGMEM =
    "==============================================\n"
    "       TUMBLLER V1.1 KEYBOARD COMMAND MAP     \n"
    "==============================================\n"
    "  's' : Stop / Standby Mode\n"
    "  'd' : High-Speed Driving Test Sequence\n"
    "  'f' : Drive Forward   (app speed)\n"
    "  'b' : Drive Backward  (app speed)\n"
    "  'l' : Turn Left       (app speed)\n"
    "  'i' : Turn Right      (app speed)\n"
    "  '1' : Follow Mode\n"
    "  '2' : Obstacle Avoidance Mode\n"
    "  '0' : Second Follow Profile (5-35cm)\n"
    "  '4' : Back-up recovery manoeuvre\n"
    "  '5' : Self-standing kick-up\n"
    "  '6' : LED brightness default   '7' : dimmer\n"
    "  '8' : LED brighter             '9' : LED off\n"
    "  '+' : Fine-Tune Zero Angle Offset (+0.1 deg, Saved to EEPROM)\n"
    "  '-' : Fine-Tune Zero Angle Offset (-0.1 deg, Saved to EEPROM)\n"
    "  'r' : RESET EEPROM Calibration to Default (-1.15 deg)\n"
    "  'c' : Run Manual Upright Zero Angle Calibration\n"
    "  't' : Toggle Speed Control Loop (Air zero testing)\n"
    "  'a' : Start Relay Auto-Tuning\n"
    "  'm' : Run Motor System Identification (Hold in air!)\n"
    "  'h'/'?': Display this Keyboard Command Guide\n"
    "==============================================\n";

void RobotController::printHelpBanner() {
    banner_pending = true;
}

// Emit the banner whenever the transport has room for it.
void RobotController::serviceBanner() {
    if (!banner_pending) return;
    if (out().flashLinePending()) return; // previous copy still going out
    out().queueFlashLine(BANNER_TEXT);
    banner_pending = false;
}


void RobotController::update() {
    unsigned long now_micros = micros();

    // Keep the serial output flowing. Doing this here (rather than printing
    // directly) is what stops the AVR core's blocking write() from stalling
    // the balance loop and starving the incoming command path.
    serviceBanner();
    out().service();

    // 5ms (5000us) -> 200Hz Loop Timing
    if (now_micros - last_control_micros >= RobotParams::CONTROL_LOOP_MICROS) {
        float dt = (float)(now_micros - last_control_micros) * 0.000001f;
        last_control_micros = now_micros;

        // 1. Update IMU Complementary Filter
        imu.update(dt);
        float current_angle = imu.getAngle();
        float gyro_x = imu.getGyroX();
        float gyro_z = imu.getGyroZ();

        // [AUTO-CALIBRATOR REMOVED]
        // The inverted-posture auto-calibrator was removed: the accelerometer
        // Z/Y bias makes the inverted zero point inherently different from the
        // upright zero point, so an inverted calibration always introduces an
        // error when the robot is flipped upright. Zero the angle with the 'c'
        // command while the robot is perfectly upright instead.

        // 2. Battery & Safety Tilt Check
        sensors.updateBatteryVoltage();
        safetyCheck(current_angle);

        // --- BOOT AUTO-KICKUP SEQUENCE ---
        // Wait 1.5s after boot to let IMU settle, then if voltage is fine, kickup
        if (boot_kickup_pending && (millis() - boot_kickup_timer_ms > RobotParams::BOOT_KICKUP_DELAY_MS)) {
            boot_kickup_pending = false; // Only trigger once
            if (!sensors.isLowBattery() && motion_mode == MODE_STOP) {
                if (current_angle > 15.0f || current_angle < -15.0f) {
                    out().println(F("[BOOT] Auto-Kickup initiated."));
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
                // [C6] AutoTune finished! runAutoTune() has written the tuned
                // gains into pid_params. Adopt them as the new BASE gains and
                // persist them: the voltage compensation below scales these
                // base gains, so writing the result anywhere else would let
                // the very next control tick throw the tuning away.
                tuned_kp_balance = pid_params.kp_balance;
                tuned_kd_balance = pid_params.kd_balance;
                pid_params.kp_balance = tuned_kp_balance;
                pid_params.kd_balance = tuned_kd_balance;
                saveTunedGains();

                motion_mode = MODE_STANDBY;
                sensors.setRGBColor(0, 255, 0); // Green to indicate success
                pid.setParams(pid_params); // Apply the new params

                out().print(F("[AUTOTUNE] Saved Tuned Gains Kp="));
                out().print(tuned_kp_balance);
                out().print(F(" Kd="));
                out().println(tuned_kd_balance);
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
                out().println(F("[SYSID] Complete. Returned to Standby."));
            }
            
            last_left_pwm = test_pwm;
            last_right_pwm = test_pwm;
            motors.setSpeeds(test_pwm, test_pwm);
            
            // SysId telemetry. Formatted as one atomic block so a frame is
            // never torn; if the link cannot keep up the transport drops
            // whole frames rather than stalling the loop.
            static unsigned long last_sysid_telemetry = 0;
            if (now_micros - last_sysid_telemetry >= 10000UL) {
                last_sysid_telemetry = now_micros;
                CharPrint line(telemetry_line, sizeof(telemetry_line));
                line.print(F("SYSID|t:"));
                line.print(elapsed);
                line.print(F(",u:"));
                line.print(test_pwm);
                line.print(F(",el:"));
                line.print(enc_left);
                line.print(F(",er:"));
                line.println(enc_right);
                out().queueLine(line.c_str(), (uint16_t)line.length());
            }
        } else if (motion_mode == MODE_BACKUP) {
            // Bounded reverse recovery manoeuvre (app button '4'): drive
            // backwards for a fixed time to push the robot off whatever it is
            // leaning on, then hand control back to the safety FSM.
            unsigned long elapsed = millis() - drive_test_start_ms;
            if (elapsed < backup_duration_ms) {
                motors.setSpeeds(-110, -110);
                last_left_pwm = -110;
                last_right_pwm = -110;
            } else {
                motion_mode = MODE_STOP;
                motors.stop();
                pid.reset();
                sensors.setRGBColor(255, 0, 0); // Warning Red
                out().println(F("[BACKUP] Complete. Waiting for the robot to settle."));
            }
        } else if (motion_mode != MODE_STOP && motion_mode != MODE_CALIBRATING) {
            // --- Voltage-Aware Gain Compensation ---
            // Motor torque ??V_bat at constant PWM duty. To keep effective loop gain
            // (Kp * Kt(V)) constant, scale Kp/Kd inversely with battery voltage.
            // [C6] The scaling is applied to the TUNED base gains, so an
            // auto-tune result survives the compensation instead of being
            // overwritten on every tick.
            float v_bat = sensors.getBatteryVoltage();
            if (v_bat < RobotParams::V_MIN_VOLTS) v_bat = RobotParams::V_MIN_VOLTS;
            if (v_bat > RobotParams::V_MAX_VOLTS) v_bat = RobotParams::V_MAX_VOLTS;
            float v_ratio = RobotParams::V_REF_VOLTS / v_bat;
            pid_params.kp_balance = tuned_kp_balance * v_ratio;
            pid_params.kd_balance = tuned_kd_balance * v_ratio;
            pid.setParams(pid_params);

            int left_pwm = 0, right_pwm = 0;
            pid.compute(current_angle, gyro_x, gyro_z, 
                        enc_left, enc_right, 
                        target_speed, target_turn, 
                        left_pwm, right_pwm);
            
            last_left_pwm = left_pwm;
            last_right_pwm = right_pwm;
            
            motors.setSpeeds(left_pwm, right_pwm);

            // ---- Telemetry Output ----
            // The line is formatted into a buffer and then queued as one
            // atomic block: printing straight to Serial would busy-wait
            // inside the AVR core's write() and stall the balance loop.
            static unsigned long last_telemetry_micros = 0;
            if (now_micros - last_telemetry_micros >= telemetry_interval_us) {
                last_telemetry_micros = now_micros;
                CharPrint line(telemetry_line, sizeof(telemetry_line));
                pid.printTelemetry(line,
                                   current_angle,
                                   (float)imu.getRawAX(),
                                   (float)imu.getRawAY(),
                                   (float)imu.getRawAZ(),
                                   (float)(left_pwm + right_pwm) * 0.5f);
                out().queueLine(line.c_str(), (uint16_t)line.length());
            }

        } else {
            motors.stop();
            pid.reset();
        }
    }
}

void RobotController::safetyCheck(float angle) {
    if (motion_mode == MODE_CALIBRATING || motion_mode == MODE_AUTOTUNE ||
        motion_mode == MODE_KICKUP || motion_mode == MODE_SYSID ||
        motion_mode == MODE_BACKUP) {
        return; // Do not interfere during active calibration, autotuning, kick-up self-standing, motor SysId or the backup manoeuvre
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
            // [C5] Clear the motion setpoints. Without this the auto-recovery
            // below would resume balancing at the speed/turn the robot was
            // using before it fell - i.e. it would silently drive off on its
            // own as soon as it was picked back up.
            target_speed = 0;
            target_turn = 0;
            motors.stop();
            pid.reset();
            // Make sure the warning is actually visible even if the app has
            // turned the LED brightness down to zero.
            if (sensors.getRGBBrightness() < 50) sensors.setRGBBrightness(50);
            sensors.setRGBColor(255, 0, 0); // Warning Red
            
            out().print(F("[SAFETY STOP] Reason: "));
            if (low_bat) {
                out().print(F("Low Battery ("));
                out().print(sensors.getBatteryVoltage());
                out().print(F("V) "));
            }
            if (is_physically_inverted) {
                out().print(F("Inverted (raw AZ="));
                out().print(imu.getRawAZ());
                out().print(F(")"));
            } else if (tilt_over) {
                out().print(F("Tilt Angle Exceeded ("));
                out().print(angle);
                out().print(F(" deg)"));
            }
            out().println();
        }
    } 
    // 2. Auto-recover ONLY when filter angle is in safe zone AND robot is not physically inverted
    else if (motion_mode == MODE_STOP && !low_bat && !is_physically_inverted
             && angle >= -15.0f && angle <= 15.0f) {
        motion_mode = MODE_STANDBY;
        pid.reset();
        sensors.setRGBOff();
        out().println(F("[SAFETY] Robot Recovered to Balance Zone. Resuming Control."));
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
            // [C4] Every branch sets BOTH setpoints. Previously the branches
            // only set one of them, so the robot kept driving at the previous
            // speed while it was steering away from an obstacle.
            if (distance_cm > 10.0f && distance_cm < 40.0f) {
                target_speed = 25;
                target_turn = 0;
                sensors.setRGBColor(0, 255, 0); // Green
            } else if (left_obstacle) {
                target_speed = 10; // Keep rolling - a balancing robot must not stall
                target_turn = -30;
            } else if (right_obstacle) {
                target_speed = 10; // Keep rolling - a balancing robot must not stall
                target_turn = 30;
            } else {
                target_speed = 0;
                target_turn = 0;
            }
            break;

        case FUNC_FOLLOW2_MODE:
            // Second follow profile (app button '0'). Same behaviour as the
            // regular follow mode but with the manufacturer's tighter
            // distance window (5cm .. 35cm).
            if (distance_cm > 5.0f && distance_cm < 35.0f) {
                target_speed = 25;
                target_turn = 0;
                sensors.setRGBColor(0, 255, 0); // Green
            } else if (left_obstacle) {
                target_speed = 10;
                target_turn = -30;
            } else if (right_obstacle) {
                target_speed = 10;
                target_turn = 30;
            } else {
                target_speed = 0;
                target_turn = 0;
            }
            break;

        case FUNC_BLUETOOTH:
            // The phone app drives the robot harder than the keyboard did -
            // the manufacturer used 80 for the app against 40 for the manual
            // controls. The movement keys (f/b/l/i) select this mode.
            switch (motion_mode) {
                case MODE_FORWARD:
                    target_speed = RobotParams::BT_SPEED;
                    target_turn = 0;
                    break;
                case MODE_BACKWARD:
                    target_speed = -RobotParams::BT_SPEED;
                    target_turn = 0;
                    break;
                case MODE_TURN_LEFT:
                    target_speed = 0;
                    target_turn = RobotParams::BT_TURN;
                    break;
                case MODE_TURN_RIGHT:
                    target_speed = 0;
                    target_turn = -RobotParams::BT_TURN;
                    break;
                default:
                    target_speed = 0;
                    target_turn = 0;
                    break;
            }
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
                    out().println(F("[DRIVE TEST] Step 1: High-Speed Forward (+35)")); 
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
                    out().println(F("[DRIVE TEST] Step 2: High-Speed Backward (-35)")); 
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
                    out().println(F("[DRIVE TEST] Step 3: High-Speed Left Turn (+35)")); 
                }
            }
            // Step 5: High-Speed Left Turn (+30 turn) for 1.0s
            else if (drive_test_step == 5) {
                target_speed = 0; target_turn = 35;
                sensors.setRGBColor(255, 0, 255); // Magenta: Left
                if (elapsed > 1000) { 
                    drive_test_step = 6; 
                    drive_test_start_ms = millis(); 
                    out().println(F("[DRIVE TEST] Step 4: High-Speed Right Turn (-35)")); 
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
                out().println(F("[DRIVE TEST] Driving Sequence Complete! Returned to Standby."));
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
                            out().println(F("[KICKUP] Chassis caught. Settling momentum..."));
                        } else {
                            motion_mode = MODE_STOP; // Failed
                            
                            // Reset params anyway
                            pid_params.speed_loop_enabled = true;
                            pid.setParams(pid_params);
                            
                            sensors.setRGBColor(255, 0, 0); // Red
                            out().println(F("[KICKUP] Failed to stand up. Stopping."));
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
                        out().println(F("[KICKUP] Settled. Speed loop engaged."));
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
            // Allowed from any state (the manufacturer app sends this as a
            // plain "make it stand up" button), but never while another
            // special routine is running.
            if (motion_mode != MODE_KICKUP && motion_mode != MODE_TRANSIENT &&
                motion_mode != MODE_AUTOTUNE && motion_mode != MODE_SYSID) {
                motion_mode = MODE_KICKUP;
                function_mode = FUNC_IDLE;
                drive_test_start_ms = millis();
                pid.reset(); // Clear old integrals before violent kick

                // CRITICAL: Disable speed PI loop during kickup!
                // Otherwise, the massive wheel spin will cause integral windup and ruin the post-kickup balance.
                pid_params.speed_loop_enabled = false;
                pid.setParams(pid_params);

                sensors.setRGBColor(255, 255, 255); // White flash
                out().println(F("[KICKUP] Initiating violent pitch recovery..."));
            }
            break;
        case 'm': // Motor System Identification (Sine Sweep)
            if (motion_mode == MODE_STANDBY || motion_mode == MODE_STOP) {
                motion_mode = MODE_SYSID;
                function_mode = FUNC_IDLE;
                drive_test_start_ms = millis();
                pid.reset();
                out().println(F("[SYSID] Initiating Motor System Identification (Sine Sweep)..."));
                out().println(F("[SYSID] HOLD THE ROBOT IN THE AIR!"));
            }
            break;
        case 'd': // Gentle Driving Test Sequence
            function_mode = FUNC_DRIVE_TEST;
            motion_mode = MODE_STANDBY;
            drive_test_step = 0;
            drive_test_start_ms = millis();
            out().println(F("[DRIVE TEST] Initiated Gentle Driving Sequence Test ('d')..."));
            break;
        case 'f': // Forward
            // [C3] Leave any automatic function mode: otherwise updateFSM()
            // overwrites these setpoints on every tick and the manual command
            // has no effect at all. The movement keys select the Bluetooth
            // profile, which drives at the higher app speed.
            function_mode = FUNC_BLUETOOTH;
            motion_mode = MODE_FORWARD;
            break;
        case 'b': // Backward
            function_mode = FUNC_BLUETOOTH;
            motion_mode = MODE_BACKWARD;
            break;
        case 'l': // Turn Left
            function_mode = FUNC_BLUETOOTH;
            motion_mode = MODE_TURN_LEFT;
            break;
        case 'i': // Turn Right
            function_mode = FUNC_BLUETOOTH;
            motion_mode = MODE_TURN_RIGHT;
            break;
        case '1': // Mode 1: Follow Mode
            function_mode = FUNC_FOLLOW_MODE;
            break;
        case '2': // Mode 2: Obstacle Avoidance Mode
            function_mode = FUNC_OBSTACLE_AVOIDANCE;
            break;
        case '0': // Mode 0: Second Follow Profile (manufacturer app button)
            function_mode = FUNC_FOLLOW2_MODE;
            out().println(F("[FOLLOW2] Second follow profile active (5-35cm)."));
            break;
        case '3': // Manufacturer app button: RGB light show
            // The vendor's light show is a set of blocking animation loops
            // which cannot run inside a 200Hz balance loop, so it is not
            // implemented here. Say so instead of silently ignoring the key.
            out().println(F("[APP] Light show is not available in this firmware."));
            break;
        case '4': // Back-up recovery (manufacturer app button)
        {
            function_mode = FUNC_IDLE;
            motion_mode = MODE_BACKUP;
            backup_duration_ms = computeBackupDurationMs();
            drive_test_start_ms = millis();
            pid.reset();
            sensors.setRGBColor(255, 128, 0); // Orange
            out().print(F("[BACKUP] Recovering by reversing for "));
            out().print(backup_duration_ms);
            out().println(F(" ms."));
            break;
        }
        case '6': // LED brightness: default
            sensors.setRGBBrightness(50);
            out().println(F("[LED] Brightness: 50"));
            break;
        case '7': // LED brightness down
        {
            uint8_t b = sensors.getRGBBrightness();
            sensors.setRGBBrightness(b > 25 ? (uint8_t)(b - 25) : (uint8_t)0);
            out().print(F("[LED] Brightness: "));
            out().println(sensors.getRGBBrightness());
            break;
        }
        case '8': // LED brightness up
        {
            uint8_t b = sensors.getRGBBrightness();
            sensors.setRGBBrightness(b < 230 ? (uint8_t)(b + 25) : (uint8_t)255);
            out().print(F("[LED] Brightness: "));
            out().println(sensors.getRGBBrightness());
            break;
        }
        case '9': // LED brightness off
            sensors.setRGBBrightness(0);
            out().println(F("[LED] Brightness: 0"));
            break;
        case 'c': // Calibrate Zero Offset on demand
            function_mode = FUNC_IDLE;
            motion_mode = MODE_CALIBRATING;
            motors.stop();
            pid.reset();
            sensors.setRGBColor(255, 0, 255); // Solid Magenta
            out().println(F("[CALIB] Manual Calibration Triggered. Keep Robot Still for 1 second..."));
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
                EEPROM.put(EEPROM_ADDR_ANGLE_VALUE, new_target);
                uint32_t magic = EEPROM_MAGIC_ANGLE;
                EEPROM.put(EEPROM_ADDR_ANGLE_MAGIC, magic);

                sensors.setRGBColor(0, 255, 0); // Green Flash OK
                out().print(F("[CALIB] New Upright Target Saved: "));
                out().println(new_target);
                delay(300);
            }
            motion_mode = MODE_STOP;
            break;
        case '+': // Increase zero offset (tilt backward)
            pid_params.target_angle += 0.1f;
            pid_params.target_angle = constrain(pid_params.target_angle, -10.0f, 10.0f);
            pid.setParams(pid_params);
            EEPROM.put(EEPROM_ADDR_ANGLE_VALUE, pid_params.target_angle);
            { uint32_t magic = EEPROM_MAGIC_ANGLE; EEPROM.put(EEPROM_ADDR_ANGLE_MAGIC, magic); }
            out().print(F("[CALIB] Target Angle Offset (+0.1 -> Saved to EEPROM): "));
            out().println(pid_params.target_angle);
            break;
        case '-': // Decrease zero offset (tilt forward)
            pid_params.target_angle -= 0.1f;
            pid_params.target_angle = constrain(pid_params.target_angle, -10.0f, 10.0f);
            pid.setParams(pid_params);
            EEPROM.put(EEPROM_ADDR_ANGLE_VALUE, pid_params.target_angle);
            { uint32_t magic = EEPROM_MAGIC_ANGLE; EEPROM.put(EEPROM_ADDR_ANGLE_MAGIC, magic); }
            out().print(F("[CALIB] Target Angle Offset (-0.1 -> Saved to EEPROM): "));
            out().println(pid_params.target_angle);
            break;
        case 'r': // Reset EEPROM calibration to firmware default
            pid_params.target_angle = RobotParams::TARGET_ANGLE_DEG;
            pid.setParams(pid_params);
            // [C6] Also drop any stored auto-tune gains so the robot returns
            // to the firmware default tuning, not just the default angle.
            tuned_kp_balance = RobotParams::KP_BALANCE;
            tuned_kd_balance = RobotParams::KD_BALANCE;
            { uint32_t invalid_magic = 0xFFFFFFFFUL; EEPROM.put(EEPROM_ADDR_ANGLE_MAGIC, invalid_magic); }
            { uint32_t invalid_magic = 0xFFFFFFFFUL; EEPROM.put(EEPROM_ADDR_GAINS_MAGIC, invalid_magic); }
            out().print(F("[EEPROM] Reset to Firmware Default ("));
            out().print(RobotParams::TARGET_ANGLE_DEG);
            out().println(F(" deg) Successful!"));
            break;
        case 't': // Toggle speed loop for true zero-point air testing
            pid_params.speed_loop_enabled = !pid_params.speed_loop_enabled;
            pid.setParams(pid_params);
            out().print(F("[TEST] Speed Loop Enabled: "));
            out().println(pid_params.speed_loop_enabled);
            break;
        case 'a': // Start Relay Auto-Tuning
            if (motion_mode != MODE_AUTOTUNE) {
                function_mode = FUNC_IDLE;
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

// Duration of the reverse recovery manoeuvre (app button '4').
// The manufacturer reversed for a time proportional to the square of the tilt
// error, ((angle - 30)^2 / 8) ms. That shape is kept here, but clamped so the
// manoeuvre can never run away.
unsigned long RobotController::computeBackupDurationMs() {
    float angle = imu.getAngle();
    float delta = angle - 30.0f;
    long ms = (long)((delta * delta) / 8.0f);
    if (ms < 100) ms = 100;
    if (ms > 600) ms = 600;
    return (unsigned long)ms;
}

// [C6] Persist the auto-tuned balance gains.
// EEPROM.update() only writes when the value actually changed, so repeated
// auto-tunes do not burn through the EEPROM's write endurance.
void RobotController::saveTunedGains() {
    EEPROM.update(EEPROM_ADDR_GAINS_KP, tuned_kp_balance);
    EEPROM.update(EEPROM_ADDR_GAINS_KD, tuned_kd_balance);
    uint32_t magic = EEPROM_MAGIC_GAINS;
    EEPROM.update(EEPROM_ADDR_GAINS_MAGIC, magic);
}
