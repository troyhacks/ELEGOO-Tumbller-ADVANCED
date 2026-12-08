#include "Sensors.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Non-blocking Aux Sensors & WS2812 RGB LED Driver
 * Rationale:
 *   - Internal 1.1V ADC Ref calibration for accurate battery voltage readings.
 *   - HC-SR04 ranging is fully non-blocking: the echo edges are captured by a
 *     pin-change interrupt, the main loop only triggers a burst and collects
 *     the result whenever it is ready.
 */

// ---------------------------------------------------------------------------
// [C2] NON-BLOCKING ULTRASONIC RANGE - PCINT EDGE CAPTURE
// ---------------------------------------------------------------------------
// The HC-SR04 echo pulse is only ~58us per cm (580us at 10cm), which is far
// shorter than the 5ms control period - polling ECHO from the main loop would
// silently miss most echoes, and pulseIn() would block the balance loop for
// up to its full timeout.
//
// ECHO is wired to A3 = PC3 = PCINT11 (PCINT group 1, vector PCINT1_vect),
// so both edges of the echo pulse are captured in hardware and the main loop
// never waits for the sensor.
//
// Pulse width validation rejects glitches (e.g. a floating / unplugged
// sensor) instead of turning them into plausible-looking distances.
// ---------------------------------------------------------------------------
#if defined(PCMSK1) && defined(PCINT11)

#define ULTRA_ECHO_MIN_US  500UL    // ~1.7cm - shorter is a glitch
#define ULTRA_ECHO_MAX_US  25000UL  // ~4.3m - longer is a glitch / no sensor

static volatile bool     ultra_echo_active = false;
static volatile uint32_t ultra_echo_start_us = 0;
static volatile uint32_t ultra_echo_duration_us = 0;
static volatile bool     ultra_echo_ready = false;

ISR(PCINT1_vect) {
    bool echo_high = (PINC & _BV(PINC3)) != 0;

    if (echo_high) {
        if (!ultra_echo_active) {
            ultra_echo_active = true;
            ultra_echo_start_us = micros();
        }
    } else if (ultra_echo_active) {
        ultra_echo_active = false;
        ultra_echo_duration_us = micros() - ultra_echo_start_us;
        ultra_echo_ready = true;
    }

    PCIFR = _BV(PCIF1); // Write-1-to-clear the group 1 flag
}
#endif

SensorArray::SensorArray()
    : rgb_pixels(NUM_PIXELS, PIN_RGB, NEO_GRB + NEO_KHZ800),
      last_voltage_time(0), last_ultrasonic_time(0), last_ir_time(0),
      battery_voltage(8.0f), low_battery(false), ir_left_counter(0), ir_right_counter(0),
      rgb_brightness(50),
      ultra_state(ULTRA_IDLE), ultra_trigger_us(0), last_distance(100.0f) {}

void SensorArray::begin() {
    analogReference(INTERNAL); // 1.1V ADC Voltage Reference

    pinMode(PIN_TRIG, OUTPUT);
    // INPUT_PULLUP keeps the ECHO line defined when the HC-SR04 is unplugged.
    // Without it the floating input can generate a stream of edges that would
    // both burn CPU and fabricate distance readings.
    pinMode(PIN_ECHO, INPUT_PULLUP);
    pinMode(PIN_IR_SEND, OUTPUT);
    pinMode(PIN_LEFT_RECEIVE, INPUT_PULLUP);
    pinMode(PIN_RIGHT_RECEIVE, INPUT_PULLUP);

    // Arm the ECHO edge capture (A3 = PC3 = PCINT11, group 1).
#if defined(PCMSK1) && defined(PCINT11)
    PCIFR = _BV(PCIF1);
    PCMSK1 |= _BV(PCINT11);
    PCICR |= _BV(PCIE1);
#endif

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
    unsigned long now = micros();

    if (ultra_state == ULTRA_WAIT_ECHO) {
        // Collect a completed measurement (if any) without blocking.
        uint32_t duration = 0;
        uint8_t sreg = SREG;
        cli();
        if (ultra_echo_ready) {
            ultra_echo_ready = false;
            duration = ultra_echo_duration_us;
        }
        SREG = sreg;

        if (duration > 0) {
            if (duration >= ULTRA_ECHO_MIN_US && duration <= ULTRA_ECHO_MAX_US) {
                last_distance = (float)duration * 0.01715f; // Speed of sound (343 m/s / 2)
            } else {
                last_distance = 300.0f; // Implausible pulse width -> out of range
            }
            ultra_state = ULTRA_IDLE;
        } else if (now - ultra_trigger_us > 25000UL) {
            // No echo at all (sensor missing / nothing in range).
            last_distance = 300.0f;
            ultra_state = ULTRA_IDLE;
        }
        // Otherwise the measurement is still in flight - keep waiting, the
        // control loop is never held up by the sensor.
    }
    else if (now - last_ultrasonic_time >= 60000UL) { // Measure every 60ms
        last_ultrasonic_time = now;

        // Discard any stale edge capture before starting a new burst.
        uint8_t sreg = SREG;
        cli();
        ultra_echo_ready = false;
        ultra_echo_active = false;
        SREG = sreg;

        digitalWrite(PIN_TRIG, LOW);
        delayMicroseconds(2);
        digitalWrite(PIN_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_TRIG, LOW);

        ultra_trigger_us = micros();
        ultra_state = ULTRA_WAIT_ECHO;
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

void SensorArray::setRGBBrightness(uint8_t brightness) {
    rgb_brightness = brightness;
    rgb_pixels.setBrightness(brightness);
    // Re-apply the current colour so the change is visible immediately.
    rgb_pixels.show();
}
