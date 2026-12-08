#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include <Arduino.h>
#include "IMU.h"
#include "Motor.h"
#include "PIDController.h"
#include "Sensors.h"
#include "SerialOut.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Main Self-Balancing Robot Controller & FSM Engine
 * Rationale: 
 *   - Encapsulates state machine (STANDBY, BALANCE, OBSTACLE_AVOIDANCE, FOLLOW_MODE, BLUETOOTH).
 *   - Runs 200Hz (5ms) precision loop using micros() non-blocking timer.
 */

enum MotionMode {
    MODE_STOP,
    MODE_STANDBY,
    MODE_FORWARD,
    MODE_BACKWARD,
    MODE_TURN_LEFT,
    MODE_TURN_RIGHT,
    MODE_CALIBRATING,
    MODE_AUTOTUNE,
    MODE_KICKUP,
    MODE_TRANSIENT,
    MODE_SYSID,
    MODE_BACKUP  // Bounded reverse recovery manoeuvre (app button '4')
};

enum FunctionMode {
    FUNC_IDLE,
    FUNC_OBSTACLE_AVOIDANCE,
    FUNC_FOLLOW_MODE,
    FUNC_FOLLOW2_MODE,  // Second follow profile (app button '0')
    FUNC_BLUETOOTH,
    FUNC_DRIVE_TEST  // Gentle Driving Test Mode ('d' command)
};

class RobotController {
public:
    RobotController();
    void begin();
    void update();
    void printHelpBanner();

    void handleCommand(char cmd);
    void setFunctionMode(FunctionMode mode);

private:
    IMUSensor imu;
    MotorDriver motors;
    PIDController pid;
    SensorArray sensors;

    PIDParameters pid_params;
    MotionMode motion_mode;
    FunctionMode function_mode;

    unsigned long last_control_micros;
    int target_speed;
    int target_turn;

    // Boot auto-kickup sequence
    bool boot_kickup_pending;
    unsigned long boot_kickup_timer_ms;

    // FSM State Variables
    unsigned long drive_test_start_ms;
    int drive_test_step;

    // Duration of the MODE_BACKUP recovery manoeuvre (app button '4')
    unsigned long backup_duration_ms;

    // Non-blocking output state
    bool banner_pending;
    unsigned long telemetry_interval_us;
    char telemetry_line[128];

    int last_left_pwm;
    int last_right_pwm;

    // [C6] Tuned base gains. The voltage compensation is applied ON TOP of
    // these, so a tuning result is never overwritten by the next control tick.
    float tuned_kp_balance;
    float tuned_kd_balance;

    void updateFSM();
    void safetyCheck(float angle);
    void saveTunedGains();
    unsigned long computeBackupDurationMs();
    void serviceBanner();
};

#endif // ROBOT_CONTROLLER_H
