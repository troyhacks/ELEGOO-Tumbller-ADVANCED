# HARDWARE_SPECS_AND_PINMAP.md

# ELEGOO Tumbller V1.1 Hardware Specifications & Pin Mapping

본 문서는 ELEGOO Tumbller V1.1 자율 밸런싱 로봇의 주요 하드웨어 부품 스펙, 전기적 특성 및 MCU(ATmega328P) IO 핀맵 명세서입니다.

---

## 1. System Main Components

| 구 분 | 부품명 / IC 모델 | 기능 및 사양 | 비 고 |
| :--- | :--- | :--- | :--- |
| **Main Controller** | Microchip ATmega328P | 8-bit AVR MCU @ 16MHz, 32KB Flash, 2KB SRAM, 1KB EEPROM | Arduino Uno / Nano 호환 |
| **IMU Sensor** | InvenSense MPU6050 | 6-axis Gyroscope & Accelerometer, I2C Interface (Address: 0x68) | 3.3V/5V LDO 탑재 |
| **Motor Driver** | Toshiba TB6612FNG | Dual H-Bridge DC Motor Driver (Max 1.2A continuous / 3.2A peak) | STBY 핀 제어 필요 |
| **DC Motors & Encoders**| N20 / TT Gear Motor | 감속기 포함 DC 모터 + Hall Effect Quadrature Encoder | 2채널 엔코더 |
| **Ultrasonic Ranging**| HC-SR04 / Compatible | Ultrasonic Distance Sensor (2cm - 400cm 범위) | Trig / Echo 핀 분리 |
| **IR Barrier / Follow**| 38kHz IR Emitter + IR Receiver | 적외선 투광(38kHz) & 좌/우 수신기(A0, A1) | obstacle & follow 모드 |
| **RGB LED** | Worldsemi WS2812B / NeoPixel | 4x Addressable Smart RGB LED | 단일 신호선 제어 |
| **Voltage Sensor** | Resistor Voltage Divider | 2S Li-ion Battery 전압 측정 (Internal 1.1V Ref) | 10k / 1.5k 분배 저항 |
| **Control / Remote** | HC-06 Bluetooth / IR Receiver | Serial UART (9600 bps) / 38kHz IR 수신기 | 무선 조종 |

---

## 2. Arduino ATmega328P Pin Allocation Table

| Pin Name | Port Pin | Primary Function | Connected Hardware Module | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **D0** | PD0 | RXD (Serial) | HC-06 Bluetooth RX | Programming / Debug Serial |
| **D1** | PD1 | TXD (Serial) | HC-06 Bluetooth TX | Programming / Debug Serial |
| **D2** | PD2 | INT0 (Interrupt 0) | Left Motor Encoder Phase A | External Interrupt |
| **D3** | PD3 | PWM / Timer2 | WS2812B RGB LED Input | 4 Pixels |
| **D4** | PD4 | PCINT20 | Right Motor Encoder Phase A | Pin Change Interrupt |
| **D5** | PD5 | PWM / Timer0 | Left Motor PWMA | TB6612FNG Speed Control |
| **D6** | PD6 | PWM / Timer0 | Right Motor PWMB | TB6612FNG Speed Control |
| **D7** | PD7 | GPIO | Left Motor AIN1 | TB6612FNG Direction |
| **D8** | PB0 | GPIO | Motor Driver STBY | Standby Control (HIGH: Enable) |
| **D9** | PB1 | PWM / Timer1 | IR Transmitter Emitter / IR Remote | 38kHz Pulse Generation |
| **D10** | PB2 | GPIO / PCINT2 | Mode Key (User Button) | Active LOW (Pull-up) |
| **D11** | PB3 | GPIO | Ultrasonic TRIG | HC-SR04 Trigger Pulse |
| **D12** | PB4 | GPIO | Right Motor BIN1 | TB6612FNG Direction |
| **D13** | PB5 | SCK / LED | System LED | On-board LED |
| **A0** | PC0 | ADC0 / PCINT8 | Left IR Obstacle Receiver | Analog / Digital Input |
| **A1** | PC1 | ADC1 / PCINT9 | Right IR Obstacle Receiver | Analog / Digital Input |
| **A2** | PC2 | ADC2 | Battery Voltage Divider | 1.1V Internal Voltage Ref |
| **A3** | PC3 | ADC3 / PCINT11 | Ultrasonic ECHO | High Pulse Width Ranging |
| **A4** | PC4 | SDA (I2C) | MPU6050 SDA | Wire Bus |
| **A5** | PC5 | SCL (I2C) | MPU6050 SCL | Wire Bus |

---

## 3. Power Supply Architecture & Electrical Parameters

- **Battery Input**: 2S Li-ion Battery Pack (7.4V Nominal, 8.4V Max, 6.8V Cut-off)
- **Voltage Divider Ratio**: $(10\text{k}\Omega + 1.5\text{k}\Omega) / 1.5\text{k}\Omega = 7.6667$
  - ATmega328P Internal ADC Reference: $1.1\text{V}$
  - Measured Voltage Formula: $V_{bat} = \frac{\text{ADC Reading} \times 1.1}{1024} \times 7.6667$
- **Motor Control Logic (TB6612FNG)**:
  - `STBY` = HIGH: Normal Operation, LOW: Shutdown
  - `AIN1 = 0, PWMA = PWM`: Forward / `AIN1 = 1, PWMA = PWM`: Reverse
  - `BIN1 = 0, PWMB = PWM`: Forward / `BIN1 = 1, PWMB = PWM`: Reverse
