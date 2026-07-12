#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include <Arduino.h>
#include "IMU.h"
#include "Motor.h"
#include "PIDController.h"
#include "Sensors.h"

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
    MODE_SYSID
};

enum FunctionMode {
    FUNC_IDLE,
    FUNC_OBSTACLE_AVOIDANCE,
    FUNC_FOLLOW_MODE,
    FUNC_BLUETOOTH,
    FUNC_DRIVE_TEST  // Gentle Driving Test Mode ('d' command)
};

class AutoCalibrator {
public:
    AutoCalibrator();
    void reset();
    // Feeds full 3D gravity vector (ax, ay, az). Returns true when a stable period is committed
    bool feed(float ax, float ay, float az, float &out_upright_offset_deg, bool &out_is_ready);

private:
    static const int BUF_SIZE = 10;
    float hist_x[BUF_SIZE];
    float hist_y[BUF_SIZE];
    float hist_z[BUF_SIZE];
    int idx;
    int count;

    bool is_ready;
    unsigned long stable_start_time;
    
    float best_offset_deg;
    float min_variance;
    float min_range;
    float filtered_variance;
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
    AutoCalibrator calibrator;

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
    
    int last_left_pwm;
    int last_right_pwm;

    void updateFSM();
    void safetyCheck(float angle);
};

#endif // ROBOT_CONTROLLER_H
