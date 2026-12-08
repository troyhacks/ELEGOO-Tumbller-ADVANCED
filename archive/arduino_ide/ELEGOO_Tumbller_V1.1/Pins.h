#ifndef PINS_H
#define PINS_H

#include <Arduino.h>

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Hardware Interface Mapping & Pin Definitions
 * Rationale: Standardizing IO pins to eliminate ad-hoc magic numbers across modules.
 */

// ---------------------------------------------------------------------------
// UART BAUD RATE
// ---------------------------------------------------------------------------
// The Bluetooth module (DX-BT16) and the USB CH340 bridge share the very same
// UART pins (D0 = RXD, D1 = TXD), so a single baud rate serves both links and
// the serial monitor has to be opened at the same rate.
//
// The DX-BT16 ships at 9600 baud - that is also what the vendor's own
// Bluetooth lesson firmware uses. Override with -DSERIAL_BAUD=<rate> in
// platformio.ini if your module has been re-configured (the module accepts
// 1200/2400/4800/9600/19200/38400/57600/115200).
// ---------------------------------------------------------------------------
#ifndef SERIAL_BAUD
#define SERIAL_BAUD 9600
#endif

// Battery Voltage Measurement Pin (Internal 1.1V Ref)
#define PIN_VOL_MEASURE     A2

// Ultrasonic Sensor Pins (HC-SR04)
#define PIN_TRIG            11
#define PIN_ECHO            A3

// IR Remote & Emitter Pins
#define PIN_IR_SEND         9
#define PIN_RECV            9

// Smart RGB LED Pin (WS2812B / NeoPixel)
#define PIN_RGB             3
#define NUM_PIXELS          4

// TB6612FNG Motor Driver Pins
#define PIN_AIN1            7
#define PIN_PWMA_LEFT       5
#define PIN_BIN1            12
#define PIN_PWMB_RIGHT      6
#define PIN_STBY            8

// Quadrature Hall Encoder Pins
#define PIN_ENCODER_LEFT_A  2   // INT0
#define PIN_ENCODER_RIGHT_A 4   // PCINT20

// IR Barrier & Tracking Receiver Pins
#define PIN_LEFT_RECEIVE    A0
#define PIN_RIGHT_RECEIVE   A1

// User Mode Switch Button Pin
#define PIN_KEY_MODE        10

#endif // PINS_H
