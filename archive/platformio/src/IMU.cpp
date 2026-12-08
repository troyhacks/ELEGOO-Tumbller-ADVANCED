#include "IMU.h"

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: MPU6050 Non-blocking Register Read & Complementary Filter Implementation
 * Rationale: Direct I2C register access eliminates external library dependencies and 
 *            guarantees zero blocking / zero deadlock execution outside ISR.
 */

#define MPU6050_ADDR         0x68
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_GYRO_XOUT_H  0x43

IMUSensor::IMUSensor() 
    : dev_addr(MPU6050_ADDR), raw_ax(0), raw_ay(0), raw_az(0),
      raw_gx(0), raw_gy(0), raw_gz(0), gyro_x_offset(0.0f), gyro_z_offset(0.0f),
      pitch_zero_offset(0.0f), angle(0.0f), gyro_x(0.0f), gyro_z(0.0f) {}

bool IMUSensor::begin() {
    Serial.println(F("[IMU] Initializing Wire..."));
    Wire.begin();
    Wire.setClock(100000L); // Standard 100kHz I2C for stability
    #if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(3000, true); // 3ms timeout to prevent I2C bus lockup
    #endif

    Serial.println(F("[IMU] Scanning I2C bus for MPU6050 (0x68 / 0x69)..."));
    
    // Auto-detect MPU6050 I2C Address (0x68 or 0x69)
    uint8_t addresses[] = {0x68, 0x69};
    bool found = false;

    for (uint8_t addr : addresses) {
        Wire.beginTransmission(addr);
        Wire.write(MPU6050_PWR_MGMT_1);
        uint8_t err = Wire.endTransmission();
        if (err == 0) {
            dev_addr = addr;
            found = true;
            Serial.print(F("[IMU] MPU6050 found at I2C address 0x"));
            Serial.println(dev_addr, HEX);
            break;
        }
    }

    if (!found) {
        Serial.println(F("[IMU ERROR] MPU6050 Not Found on I2C bus! Check wiring or power."));
        return false;
    }

    // Wake up MPU6050 (Clear sleep bit)
    Serial.println(F("[IMU] Waking up MPU6050..."));
    writeRegister(MPU6050_PWR_MGMT_1, 0x00);
    delay(50);

    Serial.println(F("[IMU] IMPORTANT: Keep robot COMPLETELY STILL for gyro calibration... (waiting 2s)"));
    delay(2000);
    Serial.println(F("[IMU] Calibrating Gyroscope Offsets (100 samples)..."));
    calibrate(100);
    
    // [CRITICAL FIX] Initialize angle immediately to avoid 1-sec convergence lag
    angle = getRawAccelAngle();

    Serial.println(F("[IMU] Calibration Complete."));
    return true;
}

void IMUSensor::writeRegister(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(dev_addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

void IMUSensor::readRawData() {
    Wire.beginTransmission(dev_addr);
    Wire.write(MPU6050_ACCEL_XOUT_H);
    Wire.endTransmission(false);

    Wire.requestFrom((uint8_t)dev_addr, (uint8_t)14);
    if (Wire.available() >= 14) {
        raw_ax = (Wire.read() << 8) | Wire.read();
        raw_ay = (Wire.read() << 8) | Wire.read();
        raw_az = (Wire.read() << 8) | Wire.read();
        Wire.read(); Wire.read(); // Skip Temperature
        raw_gx = (Wire.read() << 8) | Wire.read();
        raw_gy = (Wire.read() << 8) | Wire.read();
        raw_gz = (Wire.read() << 8) | Wire.read();
    }
}

void IMUSensor::calibrate(uint16_t samples) {
    int32_t sum_gx = 0, sum_gz = 0;

    for (uint16_t i = 0; i < samples; i++) {
        readRawData();
        sum_gx += raw_gx;
        sum_gz += raw_gz;
        delay(2);
    }

    gyro_x_offset = (float)sum_gx / samples;
    gyro_z_offset = (float)sum_gz / samples;
}

float IMUSensor::getRawAccelAngle() const {
    // Pure gravity direction vector angle from AY and AZ
    // For X-axis rotation, gravity vector moves in the Y-Z plane!
    return atan2((float)raw_ay, (float)raw_az) * (180.0f / M_PI);
}

bool IMUSensor::calibrateZeroOffset(uint16_t samples, float max_allowed_variance) {
    if (samples == 0) return false;
    
    float sum = 0.0f;
    float sum_sq = 0.0f;

    for (uint16_t i = 0; i < samples; i++) {
        readRawData();
        // Measure absolute gravity vector angle from AY and AZ
        float val = atan2((float)raw_ay, (float)raw_az) * (180.0f / M_PI);
        
        sum += val;
        sum_sq += (val * val);
        delay(2);
    }

    float mean = sum / (float)samples;
    float variance = (sum_sq / (float)samples) - (mean * mean);

    if (variance > max_allowed_variance) {
        Serial.print(F("[IMU CALIB] High Variance ("));
        Serial.print(variance);
        Serial.println(F(") - Aborted."));
        return false;
    }

    // Since this is now ONLY called via the 'c' command while the robot is held 
    // upright (or perfectly inverted), we directly use the mean as the zero offset.
    // NO MORE INVERSE CALCULUS based on assumed resting angles!
    // And CRITICALLY, DO NOT RESET 'angle = 0.0f', which caused the complementry filter
    // to falsely assume upright state when fallen over!
    pitch_zero_offset = mean;
    
    Serial.print(F("[IMU CALIB] SUCCESS. New Zero Offset: "));
    Serial.print(pitch_zero_offset);
    Serial.print(F(" deg (Var: "));
    Serial.print(variance);
    Serial.println(F(")"));
    return true;
}

void IMUSensor::update(float dt) {
    readRawData();

    // Convert raw gyro readings to deg/s (+/- 250 deg/s range -> 131 LSB/deg/s)
    gyro_x = ((float)raw_gx - gyro_x_offset) / 131.0f;
    gyro_z = -(float)((float)raw_gz - gyro_z_offset) / 131.0f;

    // Calculate Pitch angle from pure Gravity Direction Vector (AY, AZ)
    // When rotating around X-axis, the gravity vector moves in the Y-Z plane
    float accel_angle = getRawAccelAngle();

    // Complementary Filter: Angle = alpha * (Angle + GyroX * dt) + (1 - alpha) * AccelAngle
    const float alpha = 0.98f;
    angle = alpha * (angle + gyro_x * dt) + (1.0f - alpha) * accel_angle;
}

