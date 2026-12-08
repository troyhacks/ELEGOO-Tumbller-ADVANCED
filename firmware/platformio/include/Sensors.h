#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "Pins.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Auxiliary Sensor Array Management & Non-blocking RGB Indicator
 * Rationale: Manages Battery Voltage monitoring, HC-SR04 Ultrasonic Ranging,
 *            IR Barrier detection, and NeoPixel LED state feedback.
 */

class SensorArray {
public:
    SensorArray();
    void begin();

    // Voltage measurement (Non-blocking every 1000ms)
    float updateBatteryVoltage();
    bool isLowBattery() const { return low_battery; }
    float getBatteryVoltage() const { return battery_voltage; }

    // Ultrasonic Distance measurement (Non-blocking pulse reading)
    float measureDistanceCM();

    // IR Obstacle Detection
    void updateIRBarrier(bool &left_obstacle, bool &right_obstacle);

    // RGB NeoPixel status control
    void setRGBColor(uint8_t r, uint8_t g, uint8_t b);
    void setRGBOff();
    void updateRGBBlink();

    // Brightness control (the app's 6/7/8/9 buttons).
    void setRGBBrightness(uint8_t brightness);
    uint8_t getRGBBrightness() const { return rgb_brightness; }

private:
    Adafruit_NeoPixel rgb_pixels;

    unsigned long last_voltage_time;
    unsigned long last_ultrasonic_time;
    unsigned long last_ir_time;

    float battery_voltage;
    bool low_battery;

    uint8_t ir_left_counter;
    uint8_t ir_right_counter;

    uint8_t rgb_brightness;

    // [C2] Non-blocking ultrasonic state machine
    enum UltraState { ULTRA_IDLE, ULTRA_WAIT_ECHO };
    UltraState ultra_state;
    unsigned long ultra_trigger_us;
    float last_distance;
};

#endif // SENSORS_H
