#ifndef SERIAL_OUT_H
#define SERIAL_OUT_H

#include <Arduino.h>
#include <avr/pgmspace.h>

/**
 * ARCHITECTURE SPECIFICATION:
 * Logic Phase: Non-blocking serial output transport
 * Rationale:
 *   - The AVR core's HardwareSerial::write() busy-waits whenever its 64 byte
 *     TX buffer is full (cores/arduino/HardwareSerial.cpp). Printing a ~90
 *     byte telemetry line straight to Serial therefore stalls the control
 *     loop for as long as the line takes to transmit - 95ms at 9600 baud -
 *     and starves the incoming command path, so Bluetooth/serial commands
 *     only appear to work while the output is idle.
 *   - SerialOut decouples the firmware from the link: output is queued in a
 *     ring buffer and handed to the UART only when the hardware has room.
 *     The control loop never blocks, so commands are always serviced
 *     promptly no matter how much telemetry is being sent.
 *   - Whole lines are queued atomically so a frame is never torn in half.
 */

/**
 * A Print sink that formats into a caller-supplied RAM buffer.
 * Used to build a telemetry line in one piece before it is queued.
 */
class CharPrint : public Print {
public:
    CharPrint(char *buf, size_t cap) : _buf(buf), _cap(cap), _len(0) {
        if (_cap > 0) _buf[0] = '\0';
    }

    size_t write(uint8_t c) override {
        if (_len + 1 < _cap) {
            _buf[_len++] = (char)c;
            _buf[_len] = '\0';
            return 1;
        }
        return 0;
    }

    void clear() {
        _len = 0;
        if (_cap > 0) _buf[0] = '\0';
    }

    size_t length() const { return _len; }
    const char *c_str() const { return _buf; }

private:
    char *_buf;
    size_t _cap;
    size_t _len;
};

class SerialOut : public Print {
public:
    static const uint16_t CAPACITY = 256;

    void begin() {
        head = 0;
        tail = 0;
        count = 0;
        dropped_bytes = 0;
        flash_line = nullptr;
        flash_pos = 0;
        flash_len = 0;
    }

    // Queue a single byte. Never blocks; the byte is dropped when the ring is
    // full (the ring is drained continuously, so that only happens when the
    // link is slower than the data rate).
    size_t write(uint8_t c) override {
        if (count >= CAPACITY) {
            dropped_bytes++;
            return 0;
        }
        ring[tail] = c;
        tail = (tail + 1) % CAPACITY;
        count++;
        return 1;
    }

    // Queue a complete line atomically. If it does not fit it is dropped
    // whole, so a receiver never sees half a line.
    bool queueLine(const char *data, uint16_t len) {
        if (count + len > CAPACITY) {
            dropped_bytes += len;
            return false;
        }
        for (uint16_t i = 0; i < len; i++) {
            ring[tail] = (uint8_t)data[i];
            tail = (tail + 1) % CAPACITY;
        }
        count += len;
        return true;
    }

    // Hand over a flash-resident line to be emitted progressively. Long
    // messages (the help banner) use this so the control loop is never
    // stalled while a kilobyte of text is transmitted.
    void queueFlashLine(const __FlashStringHelper *line) {
        flash_line = line;
        flash_pos = 0;
        flash_len = strlen_P((const char *)line);
    }

    // Same, for a PROGMEM string that is not wrapped in F().
    void queueFlashLine(const char *line) {
        flash_line = reinterpret_cast<const __FlashStringHelper *>(line);
        flash_pos = 0;
        flash_len = strlen_P(line);
    }

    bool flashLinePending() const { return flash_line != nullptr; }

    // Move queued data towards the UART. Never blocks.
    void service() {
        // 1. Copy the pending flash line into the ring, as far as it fits.
        if (flash_line) {
            while (flash_pos < flash_len && count < CAPACITY) {
                ring[tail] = pgm_read_byte((const char *)flash_line + flash_pos);
                tail = (tail + 1) % CAPACITY;
                count++;
                flash_pos++;
            }
            if (flash_pos >= flash_len) {
                flash_line = nullptr;
                flash_pos = 0;
                flash_len = 0;
            }
        }

        // 2. Hand bytes to the UART while the hardware has room.
        int room = Serial.availableForWrite();
        while (room > 0 && count > 0) {
            Serial.write(ring[head]);
            head = (head + 1) % CAPACITY;
            count--;
            room--;
        }
    }

    uint16_t queued() const { return count; }
    uint16_t dropped() const { return dropped_bytes; }

    // Push everything out right now, blocking until the queue is empty or the
    // timeout expires. Only used during start-up, where the messages have to
    // appear before the next step (e.g. the gyro calibration prompt).
    void flushBlocking(uint32_t timeout_ms = 1000) {
        uint32_t start = millis();
        while (count > 0 && (millis() - start) < timeout_ms) {
            service();
        }
    }

private:
    uint8_t ring[CAPACITY];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint16_t dropped_bytes;

    const __FlashStringHelper *flash_line;
    uint16_t flash_pos;
    uint16_t flash_len;
};

// Single shared instance (header-only, so a function-local static keeps it
// unique across translation units).
inline SerialOut &out() {
    static SerialOut instance;
    return instance;
}

#endif // SERIAL_OUT_H
