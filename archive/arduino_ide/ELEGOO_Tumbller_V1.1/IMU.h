#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include <Wire.h>

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: 6-Axis Inertial Measurement Unit Processing & Complementary Filtering
 * Rationale: Replaced unstable I2C calls inside ISR with thread-safe, non-blocking 
 *            polled updates in main loop (200Hz) to prevent Wire/I2C deadlocks.
 */

class IMUSensor {
public:
    IMUSensor();
    bool begin();
    void update(float dt);
    void calibrate(uint16_t samples = 200);

    float getAngle() const { return angle - pitch_zero_offset; }
    float getRawAccelAngle() const;
    float getGyroX() const { return gyro_x; }
    float getGyroZ() const { return gyro_z; }
    int16_t getRawAX() const { return raw_ax; }
    int16_t getRawAY() const { return raw_ay; }
    int16_t getRawAZ() const { return raw_az; }

    bool calibrateZeroOffset(uint16_t samples = 100, float max_allowed_variance = 4.0f);
    float getZeroOffset() const { return pitch_zero_offset; }
    // Sets pitch_zero_offset AND re-anchors internal angle accumulator so that
    // getAngle() immediately reads correct zero-referenced angle (inverse calculus correctness).
    void setZeroOffsetAndSync(float measured_raw_angle) {
        pitch_zero_offset = measured_raw_angle;
        angle = measured_raw_angle; // Anchor complementary filter to current physical state
    }

private:
    uint8_t dev_addr;
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;

    float gyro_x_offset;
    float gyro_z_offset;
    float pitch_zero_offset;

    float angle;
    float gyro_x;
    float gyro_z;

    void readRawData();
    void writeRegister(uint8_t reg, uint8_t val);
};

#endif // IMU_H
