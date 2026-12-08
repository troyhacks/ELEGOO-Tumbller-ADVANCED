# ELEGOO Tumbller V1.1

Self-balancing robot car. One PlatformIO project, one source tree, several
build environments.

## The stock environment is the fallback

`nanoatmega328new` builds the manufacturer's firmware and must **always**
behave exactly like it — same app, same command set, same behaviour.

**Fixes are allowed in the stock environment. Enhancements are not.** If a
change adds a capability rather than correcting a defect, it belongs behind a
feature flag in a different environment. This is the build you flash when
something is wrong and you need a known-good reference.

```powershell
pio run -e nanoatmega328new            # build
pio run -e nanoatmega328new -t upload  # flash
```

Serial monitor at **9600**. The Bluetooth module and the USB CH340 bridge share
the same UART (D0/D1), so one rate serves both — and the module ships at 9600,
which is what the manufacturer's firmware uses.

## Layout

```
platformio.ini     environments
src/               application logic (main.cpp + the manufacturer's headers)
lib/               vendored libraries, one directory each
original_code/     the manufacturer's firmware exactly as ELEGOO ships it
docs/              manuals, datasheets, lesson code
archive/           the previous "advanced" firmware, parked
```

`original_code/Tumbller_Code_20240301/Tumbller` is byte-identical to ELEGOO's
own *"TumbllerV1.1 Self-Balancing Car Tutorial 2024.03.01"* download and is
never edited. It is the reference the stock environment is judged against.

The split between `src/` and `lib/` exists so a future chipset can exclude
AVR-only libraries (`MsTimer2`, `EnableInterrupt`) with `lib_ignore` in its own
environment, without disturbing the stock build.

[`docs/functions/MOVEMENT_MODES.md`](docs/functions/MOVEMENT_MODES.md) explains
how the built-in movement modes work — follow, follow 2, obstacle avoidance and
manual driving — read off the code, with `file:line` references throughout.

## The app

The official ELEGOO app drives the car over Bluetooth at 9600 baud with
single-character commands:

| msg | action | | msg | action |
| :--- | :--- | :--- | :--- | :--- |
| `f` `b` `l` `i` | forward / back / left / right | | `3` | RGB light show |
| `s` | stop → standby | | `4` | back-up recovery |
| `1` | follow mode | | `5` | stand up |
| `2` | obstacle avoidance | | `6` `7` `8` `9` | LED brightness set / − / + / off |
| `0` | follow mode 2 | | `*` `#` | accepted, no action |

Its **DIY page** has two halves: a serial console (log area, text box, `send`)
and a 12-slot grid of custom buttons. Each custom button carries a name, a
colour, and a **Message** sent as either a String or raw Hex — and the message
is one of the characters above.

The console's free-text box is a hazard in the stock parser: it assigns any
incoming byte to `key_value`, so typing `hello` makes the car eat
`h`,`e`,`l`,`l`,`o` — and the `l` is *turn left*. The stock environment gates
this: unknown bytes are dropped instead of being fed to the command handler.

Whether the DIY log displays anything the car sends is a separate question —
see `docs/datasheets/Related chip information/Bluetooth specification.pdf`.
The module exposes service `FFE0` with `FFE1` (Notify + Write) and `FFE2`
(Write only); the app must subscribe to `FFE1` notifications for car→phone data
to appear.

## Adding things

- **A chipset** (e.g. an ESP32-S3 drop-in for the Nano): a new `[env:]`, a
  pin/timer/interrupt mapping, and `lib_ignore` for the AVR-only libraries.
- **A feature**: a guard in the source, enabled by a build flag, never enabled
  in the stock environment.

## Archive

`archive/` holds the previous "advanced" firmware — its own PlatformIO
project (`platformio/`), the generated Arduino sketch (`arduino_ide/`), the
parameter file, the analysis tools and the improvement report. It is parked,
not deleted, and nothing in `src/` depends on it.

Its experiments are meant to be brought back into the main tree one at a time,
each behind a build flag, so the stock environment keeps behaving like the
manufacturer's firmware throughout.

## Notes

- The original reads **both** encoder channels: left on INT0 plus a pin-change
  interrupt, right on PD4 via PCINT group 2. In a built image, `__vector_1`,
  `__vector_3`, `__vector_4` and `__vector_5` are all populated — that is how
  you confirm the PCINT wiring survived a build.
- The original has no EEPROM calibration: its zero angle is a compile-time
  constant.
- The stock telemetry is a single `Serial.println(kalmanfilter.angle)` every
  100 ms — about 8 bytes, ~2 ms at 9600. It does not interfere with the
  command path.
- `voltage.h` flashes the LED red below 7.8 V and cuts the motors
  (`motion_mode = STOP`, `STBY_PIN` low) below 7.0 V. On a tired 2S pack that
  trips under load mid-drive.
