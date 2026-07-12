#include <Arduino.h>
#include "RobotController.h"
#include "CalibDebug.h"

RobotController robot;

void setup() {
    // 2-second silent window on power-up so CH340 DTR reset can freely enter bootloader
    // without RX/TX line collision from previous firmware serial output.
    delay(2000);
    Serial.begin(115200);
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
#endif
}

