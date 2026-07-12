#include "Sensors.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Non-blocking Aux Sensors & WS2812 RGB LED Driver
 * Rationale: 
 *   - Internal 1.1V ADC Ref calibration for accurate battery voltage readings.
 *   - PulseIn timeout bounded to 15ms to avoid main loop latency spike.
 */

SensorArray::SensorArray()
    : rgb_pixels(NUM_PIXELS, PIN_RGB, NEO_GRB + NEO_KHZ800),
      last_voltage_time(0), last_ultrasonic_time(0), last_ir_time(0),
      battery_voltage(8.0f), low_battery(false), ir_left_counter(0), ir_right_counter(0) {}

void SensorArray::begin() {
    analogReference(INTERNAL); // 1.1V ADC Voltage Reference

    pinMode(PIN_TRIG, OUTPUT);
    pinMode(PIN_ECHO, INPUT);
    pinMode(PIN_IR_SEND, OUTPUT);
    pinMode(PIN_LEFT_RECEIVE, INPUT_PULLUP);
    pinMode(PIN_RIGHT_RECEIVE, INPUT_PULLUP);

    rgb_pixels.begin();
    rgb_pixels.setBrightness(50);
    setRGBColor(0, 0, 255); // Blue during startup initialization
}

float SensorArray::updateBatteryVoltage() {
    unsigned long now = millis();
    if (now - last_voltage_time >= 1000) {
        last_voltage_time = now;
        
        int adc_raw = analogRead(PIN_VOL_MEASURE);
        // Voltage Divider: R1 = 10k, R2 = 1.5k -> Factor = (10 + 1.5) / 1.5 = 7.6667
        battery_voltage = ((float)adc_raw * 1.1f / 1024.0f) * 7.6667f;

        if (battery_voltage < 6.2f) {
            low_battery = true;
        } else if (battery_voltage > 6.6f) {
            low_battery = false;
        }
    }
    return battery_voltage;
}

float SensorArray::measureDistanceCM() {
    unsigned long now = millis();
    static float last_distance = 100.0f;

    if (now - last_ultrasonic_time >= 60) { // Measure every 60ms
        last_ultrasonic_time = now;

        digitalWrite(PIN_TRIG, LOW);
        delayMicroseconds(2);
        digitalWrite(PIN_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_TRIG, LOW);

        // Max timeout 15,000us ~ 2.5 meters
        unsigned long duration = pulseIn(PIN_ECHO, HIGH, 15000UL);
        if (duration > 0) {
            last_distance = (float)duration * 0.01715f; // Speed of sound (343 m/s / 2)
        } else {
            last_distance = 300.0f; // Out of range
        }
    }
    return last_distance;
}

void SensorArray::updateIRBarrier(bool &left_obstacle, bool &right_obstacle) {
    unsigned long now = millis();
    if (now - last_ir_time >= 30) {
        last_ir_time = now;

        // Pulse IR Emitter 38kHz
        for (int i = 0; i < 20; i++) {
            digitalWrite(PIN_IR_SEND, HIGH);
            delayMicroseconds(9);
            digitalWrite(PIN_IR_SEND, LOW);
            delayMicroseconds(9);
        }

        bool raw_left = (digitalRead(PIN_LEFT_RECEIVE) == LOW);
        bool raw_right = (digitalRead(PIN_RIGHT_RECEIVE) == LOW);

        ir_left_counter = raw_left ? (ir_left_counter + 1) : 0;
        ir_right_counter = raw_right ? (ir_right_counter + 1) : 0;

        left_obstacle = (ir_left_counter >= 2);
        right_obstacle = (ir_right_counter >= 2);
    }
}

void SensorArray::setRGBColor(uint8_t r, uint8_t g, uint8_t b) {
    for (uint16_t i = 0; i < NUM_PIXELS; i++) {
        rgb_pixels.setPixelColor(i, rgb_pixels.Color(r, g, b));
    }
    rgb_pixels.show();
}

void SensorArray::setRGBOff() {
    rgb_pixels.clear();
    rgb_pixels.show();
}
