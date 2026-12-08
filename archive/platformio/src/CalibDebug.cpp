#ifdef RUN_CALIB_DEBUG
#include <Arduino.h>
#include "CalibDebug.h"
#include "IMU.h"
#include <math.h>

IMUSensor debugImu;

#define BUF_SIZE 50
float hist_y[BUF_SIZE];
float hist_z[BUF_SIZE];
int buf_idx = 0;
int buf_count = 0;

enum DebugState {
    STATE_UNSTABLE,
    STATE_STABLE_WAIT,
    STATE_COLLECTING
};

DebugState state = STATE_UNSTABLE;
unsigned long stable_start_time = 0;

void setupCalibDebug() {
    Serial.println(F("\n\n=========================================="));
    Serial.println(F(" [CALIBRATION DEBUG MODE] Active"));
    Serial.println(F("=========================================="));
    Serial.println(F("[DEBUG] Ready. Hold robot still to measure."));
}

void loopCalibDebug() {
    static unsigned long last_time = 0;
    unsigned long now = millis();
    if (now - last_time < 10) return; // 100Hz loop
    last_time = now;

    debugImu.update(0.01f);
    float ay = (float)debugImu.getRawAY();
    float az = (float)debugImu.getRawAZ();

    hist_y[buf_idx] = ay;
    hist_z[buf_idx] = az;
    buf_idx = (buf_idx + 1) % BUF_SIZE;
    if (buf_count < BUF_SIZE) buf_count++;

    if (buf_count < BUF_SIZE) return;

    // Calculate mean
    float sum_y = 0, sum_z = 0;
    for (int i=0; i<BUF_SIZE; i++) { 
        sum_y += hist_y[i]; 
        sum_z += hist_z[i]; 
    }
    float my = sum_y / BUF_SIZE;
    float mz = sum_z / BUF_SIZE;

    // Calculate variance
    float sum_sq_diff = 0;
    float yz_mag_sq = my*my + mz*mz;
    float yz_norm = sqrt(yz_mag_sq);
    if (yz_norm < 1.0f) return;

    float py = my / yz_norm;
    for (int i=0; i<BUF_SIZE; i++) {
        float mag = sqrt(hist_y[i]*hist_y[i] + hist_z[i]*hist_z[i]);
        if (mag > 1.0f) {
            float d = (hist_y[i]/mag) - py;
            sum_sq_diff += d*d;
        }
    }
    float variance = (sum_sq_diff / BUF_SIZE) * 10000.0f;

    bool is_stable = (variance < 5.0f);

    if (state == STATE_UNSTABLE) {
        if (is_stable) {
            state = STATE_STABLE_WAIT;
            stable_start_time = millis();
        }
    } 
    else if (state == STATE_STABLE_WAIT) {
        if (!is_stable) {
            state = STATE_UNSTABLE;
        } else if (millis() - stable_start_time > 1500) { // Wait 1.5s for perfect stillness
            state = STATE_COLLECTING;
            Serial.println(F("\n[DEBUG] --- MEASUREMENT CAPTURED ---"));
            Serial.print(F("Variance: ")); Serial.println(variance);
            Serial.print(F("Mean Y:   ")); Serial.println(my);
            Serial.print(F("Mean Z:   ")); Serial.println(mz);
            
            float raw_angle = atan2(my, mz) * (180.0f / M_PI);
            Serial.print(F("atan2(Y,Z) Angle: ")); Serial.println(raw_angle);
            
            // Inverted Math Output
            float dev_inv = (raw_angle > 0.0f) ? (raw_angle - 180.0f) : (raw_angle + 180.0f);
            Serial.print(F("If Inverted -> Dev: ")); Serial.print(dev_inv);
            Serial.print(F(" | Final Offset: ")); Serial.println(-dev_inv);

            // Upright Math Output
            float dev_up = raw_angle;
            Serial.print(F("If Upright  -> Dev: ")); Serial.print(dev_up);
            Serial.print(F(" | Final Offset: ")); Serial.println(-dev_up);
            
            Serial.println(F(">> Move robot to destabilize and measure again..."));
        }
    }
    else if (state == STATE_COLLECTING) {
        if (!is_stable) { // User moved it
            state = STATE_UNSTABLE;
            Serial.println(F("[DEBUG] Unstable. Waiting for next stable pose..."));
            buf_count = 0; // Clear buffer
        }
    }
}

#endif  // RUN_CALIB_DEBUG