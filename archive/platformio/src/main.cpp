#include <Arduino.h>
#include "RobotController.h"
#include "CalibDebug.h"
#include "Pins.h"

RobotController robot;

void setup() {
    // 2-second silent window on power-up so CH340 DTR reset can freely enter bootloader
    // without RX/TX line collision from previous firmware serial output.
    delay(2000);
    // NOTE: the Bluetooth module shares this UART, so SERIAL_BAUD must match
    // the module's configuration (9600 on a factory DX-BT16).
    Serial.begin(SERIAL_BAUD);
    delay(100);
    robot.begin();

#ifdef RUN_CALIB_DEBUG
    setupCalibDebug();
#endif
}

void loop() {
#ifdef RUN_CALIB_DEBUG
    loopCalibDebug();
#else
    if (Serial.available()) {
        char cmd = (char)Serial.read();
        robot.handleCommand(cmd);
    }

    robot.update();

    // Drain any queued serial output outside the control loop so a burst of
    // telemetry can never delay command handling.
    out().service();
#endif
}

