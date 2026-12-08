# Built-in movement modes

How the stock firmware decides what the wheels do. Everything below is read
off `src/`; the file and line references are to the current tree, so any
claim here can be checked against the code in a few seconds.

## 1. Two independent state variables

`src/mode.h` defines both, and both are plain globals.

`function_mode` — *who* is deciding:

| value | meaning |
| :--- | :--- |
| `IDLE` | nobody; waiting for a command |
| `IRREMOTE` | infrared remote — a stub, never entered (§7) |
| `OBSTACLE` | obstacle avoidance (`2`) |
| `FOLLOW` | follow mode (`1`) |
| `BLUETOOTH` | manual driving from the app (`f` `b` `l` `i`) |
| `FOLLOW2` | follow mode 2 (`0`) |

`motion_mode` — *what the wheels are asked to do*:

| value | meaning |
| :--- | :--- |
| `STANDBY` | hold balance, zero speed and turn |
| `FORWARD` / `BACKWARD` / `TURNLEFT` / `TURNRIGHT` | drive |
| `STOP` | motors off, waiting to be righted |
| `START` | stand-up attempt |

Initial values are `function_mode = IDLE` and `motion_mode = START`.

The two axes are orthogonal. `function_mode` selects the behaviour that
*writes* `motion_mode`; `motion_mode` selects the speed and turn targets.
An autonomous mode that sees nothing writes `STANDBY`, which is how "hold
still" is expressed — there is no separate "waiting" motion.

`function_mode` is written in exactly these places:

| where | value |
| :--- | :--- |
| `Command.h:86` (parser, on `f` `b` `l` `i`) | `BLUETOOTH` |
| `Command.h:90` (parser, on `s`) | `IDLE` |
| `Command.h:33` (onboard button, mode 0) | `IDLE` |
| `main.cpp:166` (`setMotionState`, `STOP` branch) | `IDLE` |
| `main.cpp:226`, `:231`, `:277`, `:324` (command handler) | `FOLLOW`, `OBSTACLE`, `IDLE`, `FOLLOW2` |

Nothing anywhere writes `IRREMOTE`.

## 2. Who runs what, and how often

Three execution contexts:

1. **`balanceCar()`** — a `MsTimer2` interrupt every 5 ms (200 Hz),
   `BalanceCar.h:77`, armed at `BalanceCar.h:178`.
2. **`loop()`** — as fast as it can, `main.cpp:353`.
3. **Pin interrupts** — encoders, mode button, IR receivers, ultrasonic echo.

Each `loop()` pass runs, in this order:

1. `getKeyValue()` — onboard mode button
2. `getBluetoothData()` — one byte from the UART
3. `keyEventHandle()` — act on `key_value`
4. `getDistance()` — ultrasonic trigger every 50 ms
5. `voltageMeasure()` — battery, every 1 s
6. `setMotionState()` — `motion_mode` × `function_mode` → speed/turn targets
7. `functionMode()` — run the autonomous behaviour
8. `checkObstacle()` — IR emitters and obstacle flags
9. `rgb.blink(100)` — LED animation
10. telemetry: `Serial.println(kalmanfilter.angle)` every 100 ms
11. for the first 10 ms after boot: force `IDLE` / `STOP` / `carStop()`;
    at exactly 2000 ms: inject `key_value = '5'`

The order matters: parsing and the command handler run *before* the mode
logic, so a command takes effect in the same pass it arrives.

### The 200 Hz control interrupt

`balanceCar()`, `BalanceCar.h:77-154`:

- **Encoders** — counts since the last tick are accumulated, signed by the
  direction of the current PWM command (`:80-83`). A single-channel encoder
  cannot report direction, so the code takes the sign from what it asked
  for.
- **Angle** — Kalman filter over the MPU6050 (`:84-86`).
- **Balance, PD, every tick** —
  `55 × (angle − angle_zero) + 0.75 × (Gyro_x − angular_velocity_zero)` (`:87`).
- **Speed and turn, every 8th tick** (40 ms, 25 Hz) (`:89-103`):
  average encoder count → 0.7/0.3 low-pass → integral against
  `setting_car_speed`, clamped ±3000 → `−10 × speed − 0.26 × integral`;
  turn is `setting_turn_speed + 0.5 × Gyro_z`.
- **Mix** (`:105-109`) — `pwm_left = balance − speed − turn`,
  `pwm_right = balance − speed + turn`, clamped to ±255. A positive
  `setting_turn_speed` therefore slows the left wheel and speeds the right:
  **positive turn = left**.
- **Tilt trip** (`:110-114`) — if `motion_mode` is neither `START` nor
  `STOP` and the angle leaves ±22°, set `motion_mode = STOP` and call
  `carStop()`.
- **`STOP` handling** (`:116-130`) — zero the integral, the speed target and
  both PWMs; call `carStop()` unless `key_flag == '4'` (§5).
- **Otherwise** (`:131-153`) — write the direction pins and PWM.
  `AIN1` / `BIN1` HIGH means reverse.

The speed loop compares the filtered average encoder count over its 40 ms
window against `setting_car_speed`, so the numbers in §3 are in **encoder
edge counts per 40 ms** — 80 is about 2000 edges per second.

## 3. `setMotionState()` — the speed and turn table

`main.cpp:59-195`. Runs every `loop()` pass and writes `setting_car_speed`
and `setting_turn_speed` for the 200 Hz loop to consume.

| `motion_mode` | `function_mode` | speed | turn |
| :--- | :--- | ---: | ---: |
| `FORWARD` | `FOLLOW`, `FOLLOW2` | 20 | 0 |
| | `BLUETOOTH` | 80 | *unchanged* |
| | `IRREMOTE` | 80 | 0 |
| | `IDLE`, `OBSTACLE` (default) | 40 | 0 |
| `BACKWARD` | `FOLLOW`, `FOLLOW2` | −20 | 0 |
| | `BLUETOOTH` | −80 | *unchanged* |
| | `IRREMOTE` | −80 | 0 |
| | default | −40 | 0 |
| `TURNLEFT` | `FOLLOW`, `FOLLOW2` | 0 | 50 |
| | `BLUETOOTH` | *unchanged* | 80 |
| | `IRREMOTE` | 0 | 80 |
| | default | 0 | 50 |
| `TURNRIGHT` | `FOLLOW`, `FOLLOW2` | 0 | −50 |
| | `BLUETOOTH` | *unchanged* | −80 |
| | `IRREMOTE` | 0 | −80 |
| | default | 0 | −50 |
| `STANDBY` | any | 0 | 0 |
| `STOP`, `START` | — | see §4 | |

The *unchanged* cells are deliberate in the manufacturer's code. In
`BLUETOOTH` the two axes are independent, so pressing `l` while holding `f`
keeps the forward speed and adds a turn — that is how the app's arrow
buttons arc. The price is that a value survives until something writes it;
`s` (→ `STANDBY`) is what zeroes both.

`STOP` and `START` write no targets here. The 200 Hz loop zeroes
`setting_car_speed` while in `STOP` (`BalanceCar.h:116-130`), but it does
not touch `setting_turn_speed` — see §11.7.

## 4. `STANDBY`, `STOP` and `START`

- **`STANDBY`** (`main.cpp:159-162`) — speed 0, turn 0. The balance loop
  holds the car upright.
- **`STOP`** (`main.cpp:163-173`) — once `millis() − start_prev_time > 1000`,
  set `function_mode = IDLE`; if the angle is within ±22°, go to `STANDBY`
  and switch the LEDs off. Otherwise stay in `STOP`. The 200 Hz loop keeps
  the motors off the whole time.
- **`START`** (`main.cpp:174-191`) — once
  `millis() − start_prev_time > 2000`: angle within ±22° → clear the speed
  integral, speed 0, `STANDBY`, LEDs off; otherwise `STOP`, `carStop()`,
  solid red.

`start_prev_time` is set in `setup()`, on `4` and on `5`. Despite the name
it is "the time of the last start attempt", and both `STOP` (1 s) and
`START` (2 s) measure from it.

`STOP` is entered by the tilt trip in the 200 Hz loop, by `START` failing
its angle check, by the battery falling below 7.0 V, or by `4`. It is left
through the 1 s + angle check, or by any drive command.

**Boot sequence.** `motion_mode` starts as `START`, but the first 10 ms
force `STOP`. One second after boot the `STOP` branch runs, so a car that is
already within ±22° starts balancing at about 1 s. At exactly 2000 ms the
loop injects `key_value = '5'`, which forces a fresh `START` cycle; its
verdict lands about 4 s after power-up. During `START` the balance loop
keeps driving the motors, but the tilt trip is disabled.

## 5. Commands

| byte | parser side effect | handler effect |
| :--- | :--- | :--- |
| `f` `b` `l` `i` | `function_mode = BLUETOOTH` | `motion_mode` = `FORWARD` / `BACKWARD` / `TURNLEFT` / `TURNRIGHT`; blue flash front / back / left / right |
| `s` | `function_mode = IDLE` | `motion_mode = STANDBY`, LEDs off |
| `1` | — | `function_mode = FOLLOW`, `follow_flag = 0`, `follow_prev_time = millis()` |
| `2` | — | `function_mode = OBSTACLE`, `obstacle_avoidance_flag = 0` |
| `0` | — | `function_mode = FOLLOW2`, `follow_flag = 0`, `follow_prev_time = millis()` |
| `3` | — | light show: `rgb.flag` 1→6, one effect per press |
| `4` | — | back-up recovery (below) |
| `5` | — | stand up → `START` (below) |
| `6` | — | brightness = 50 |
| `7` | — | brightness −25, floor 0; red flash |
| `8` | — | brightness +25, cap 255; red flash |
| `9` | — | brightness = 0 |
| `*` `#` | — | accepted, no action |

The parser (`Command.h:76-96`) accepts only these 18 bytes and drops
everything else — that is the DIY-console gate. Anything outside the set is
read off the UART and discarded before `keyEventHandle()` can see it.

**Bookkeeping.** `keyEventHandle()` copies `key_value` into `key_flag` at
the top (`main.cpp:201`) and clears `key_value` at the end only if the two
still match (`:335-338`). A command that arrives while a handler is blocking
— the light show, the back-up `delay()` — therefore survives to the next
pass instead of being lost.

### Back-up recovery (`4`), `main.cpp:276-284`

`function_mode = IDLE`, `motion_mode = STOP`, `carBack(110)`,
`delay((angle − 30)² / 8)`, `carStop()`, `start_prev_time = millis()`, solid
red. The push lasts longer the further the body is from 30°: 0 ms at 30°,
112 ms at 0°, 450 ms at −30°. It is meant to rock a fallen car back toward
upright so `5` can catch it.

The `key_flag != '4'` test in the 200 Hz loop (`BalanceCar.h:116`) is what
keeps that loop from calling `carStop()` in the middle of the push — the two
routines would otherwise fight over the direction pins.

### Stand up (`5`), `main.cpp:285-292`

`motion_mode = START` unconditionally. The guarded block only stops
`start_prev_time` from being reset more often than every 500 ms. Two seconds
later `START` decides (§4).

### Onboard mode button (D10)

`keyValue()` (`Command.h:9-22`) runs on a falling edge with a 500 ms
debounce and cycles `key_mode` 0→4→0. `getKeyValue()` (`Command.h:24-53`)
turns each change into a command: 0 → `s` (and `IDLE`), 1 → `1`, 2 → `2`,
3 → `0`, 4 → `3`. So the button alone reaches stop, follow, obstacle,
follow 2 and the light show — everything except manual driving, `4` and `5`.

## 6. The autonomous function modes

`functionMode()` (`main.cpp:35-57`) dispatches on `function_mode`.
`IDLE`, `IRREMOTE` and `BLUETOOTH` do nothing there.

### `FOLLOW` (`1`) — `Ultrasonic.h:287-358`

Thresholds: 3 cm and 35 cm. State is `follow_flag`.

| state | condition | result |
| :--- | :--- | :--- |
| 0 — armed | less than 500 ms since `follow_prev_time` | `STANDBY`, solid green |
| | 500 ms elapsed, either IR sensor blocked | → state 1 |
| | 500 ms elapsed, distance in (3, 35) | → state 2 |
| | 500 ms elapsed, nothing seen | refresh `follow_prev_time`, keep waiting |
| 1 — IR tracking | left only | `TURNLEFT`, green left flash |
| | right only | `TURNRIGHT`, green right flash |
| | both | `FORWARD`, green front flash |
| | neither | → state 0, `STANDBY`, solid green |
| 2 — ultrasonic tracking | distance in (3, 35) | `FORWARD`, green front flash |
| | otherwise | → state 0, `STANDBY`, solid green |

Speeds: 20 forward, ±50 turn. The 500 ms arming window is why the car does
not lurch at whatever happens to be in front of it the moment `1` is
pressed, and why losing the target costs another 500 ms before it looks
again.

### `FOLLOW2` (`0`) — `Ultrasonic.h:360-431`

The same state machine with two differences: the near threshold is 5 cm
instead of 3, and both tracking states drive **`BACKWARD`** instead of
`FORWARD`. So instead of closing on a target, `FOLLOW2` backs away from it
until it is out of range. Speeds: −20, ±50 turn.

### `OBSTACLE` (`2`) — `Ultrasonic.h:194-285`

Thresholds: `super_min` 3, `distance_min` 10, `distance_max` 45,
`super_max` 400 (cm). State is `obstacle_avoidance_flag`, plus `turn_count`.

1. **Both IR sensors blocked** — distance in [10, 45] → turn (`TURNRIGHT`
   if `turn_count >= 0`, else `TURNLEFT`, adjusting `turn_count`);
   otherwise `BACKWARD`.
2. **Left only** → `TURNRIGHT`. **Right only** → `TURNLEFT`. Both turn
   *away* from the blocked side.
3. **Neither blocked**:
   - flag 0 (cruise): distance < 45 **or** > 400 → flag 1, `STANDBY`, solid
     yellow; otherwise `FORWARD`, yellow front flash.
   - flag 1 (decide): distance in [45, 400] → flag 0, `FORWARD`;
     distance in [3, 10] → `BACKWARD`; anything else → turn as in (1).

Speeds: 40 forward and back, ±50 turn. A reading above 400 cm means a very
long echo pulse — nothing close, or a late or spurious echo — and is
treated as blocked.

## 7. `IRREMOTE` — present, wired for speed, never entered

Nobody uses it, and nothing in the firmware can reach it, but the slot is
real and worth recording.

**What exists:**

- the enum value (`mode.h:4`);
- `setMotionState()` branches for all four drive motions
  (`main.cpp:77`, `:101`, `:125`, `:149`): 80 forward, −80 back, ±80 turn,
  with **both** axes written explicitly — unlike `BLUETOOTH`, which leaves
  one axis alone;
- an empty `case IRREMOTE:` in `functionMode()` (`main.cpp:41-42`), so
  nothing would override `motion_mode` while it was active;
- `#define RECV_PIN 9` (`Pins.h:7`).

**What does not exist:**

- no assignment of `function_mode = IRREMOTE` anywhere — not in the parser,
  the command handler, the onboard button, or the autonomous modes;
- no IR *decoder*: no `IRremote`-style library in `lib/`, no receive
  interrupt, no command table. The only infrared code in the tree is the
  **emitter** for the obstacle sensors (`send38K`, `Ultrasonic.h:68-77`);
- `RECV_PIN` is never read, and it collides with `IR_SEND_PIN` — both are
  pin 9.

The manufacturer's own download has the identical stub
(`original_code/Tumbller_Code_20240301/Tumbller/Tumbller.ino` and
`mode.h`) and no decoder either. So this is a vestigial slot in the vendor
firmware, not something a later edit removed.

**If it were ever filled in:** a decoder would set
`function_mode = IRREMOTE` and write `motion_mode` from the received key,
and the table in §3 would already give it the same speeds as Bluetooth
driving with both axes explicit. Nothing else would need to change. That
would be an enhancement, so it belongs behind a build flag in a non-stock
environment — the stock build must keep behaving exactly like the
manufacturer's firmware.

## 8. Sensors

### Ultrasonic — TRIG D11, ECHO A3

`getDistance()` (`Ultrasonic.h:448-461`) fires a 10 µs trigger every 50 ms;
the echo is timed by a pin-change interrupt on A3 and
`distance_value = Δt × 0.017` cm (`Ultrasonic.h:433-446`). There is **no
timeout**: if no echo returns, the previous value stays. `distance_value`
is not cleared when a mode starts.

### IR obstacle sensors — emitter D9, receivers A0 / A1

`checkObstacle()` (`Ultrasonic.h:123-192`) runs every `loop()` pass:

- a 39-pulse burst on D9 every 15 ms (the comment calls it 38 kHz);
- the receiver interrupts on A0 / A1 count one per burst
  (`leftReceive` / `rightReceive`, `:83-110`); about three bursts land in
  each 50 ms window, which is why the raw threshold is 3;
- every 50 ms the window is reduced to one sample and pushed into a
  10-sample ring filter (`:41-62`); `left_is_obstacle` / `right_is_obstacle`
  are true when at least 5 of the last 10 windows were true.

This runs in **every** mode: the emitters are always firing and the flags
are always live; only the mode logic consumes them.

The left branch also sets `left_is_obstacle = true` from the raw count
(`:136-138`) and then immediately overwrites it from the filter — dead code,
harmless.

### Battery — A2

`voltageMeasure()` (`voltage.h:7-37`) samples once a second against the
1.1 V internal reference through an 11.5 / 1.5 divider:

| voltage | effect |
| :--- | :--- |
| above 7.8 V | clear the low flag, LEDs off, `STBY_PIN` HIGH |
| 7.8 V or less | set the low flag; flash red while in `STANDBY`, `STOP` or `START` |
| below 7.0 V | `motion_mode = STOP` and `STBY_PIN` LOW (motor driver disabled) |

The interlock is polled from `loop()`, not from the interrupt, so it acts
within about a second.

## 9. LED feedback — 4 NeoPixels on D3

`rgb.blink(100)` (`Rgb.h:359-384`) alternates `led_rgb_new` for 100 ms and
`led_rgb_old` for 100 ms, every `loop()` pass. The "bright" helpers set
both buffers to the same colour (solid); the "flash" helpers set `old` to
black (blinking); `lightOff()` sets both black.

Pixel positions, taken from the vendor's own naming (`Rgb.h:405-424`):
front = 2 and 3, back = 0 and 1, left = 1 and 2, right = 0 and 3.

| colour | meaning |
| :--- | :--- |
| blue | manual driving; the flashing side shows the direction |
| green | follow modes |
| yellow | obstacle avoidance |
| red | stop, fault, low battery |
| animated effects | light show (`3`) |

## 10. Timing summary

| what | period |
| :--- | :--- |
| balance interrupt | 5 ms (200 Hz) |
| speed and turn loop | 40 ms (every 8th interrupt tick) |
| ultrasonic trigger | 50 ms |
| IR burst / IR evaluation | 15 ms / 50 ms |
| battery | 1 s |
| telemetry `println(angle)` | 100 ms |
| LED blink | 100 ms on, 100 ms off |
| mode-button debounce | 500 ms |
| follow arming window | 500 ms |
| `STOP` → `STANDBY` | 1 s after the last start attempt, angle within ±22° |
| `START` verdict | 2 s after the last start attempt |

## 11. Things the code does that are easy to miss

1. **`turn_count` latches.** In obstacle avoidance it is never reset and
   only moves away from zero, so once it goes negative every later escape
   turn is LEFT for the rest of the session.
2. **Dead timestamp.** `obstacle_avoidance_prev_time` is written on `2`
   (`main.cpp:233`) and never read.
3. **Stale distance.** `distance_value` has no timeout and is not cleared
   on mode entry, so a lost echo leaves a reading the mode logic keeps
   using.
4. **One-shot boot trigger.** `millis() − start_time == 2000`
   (`main.cpp:377`) fires only if a `loop()` pass lands exactly on 2000 ms.
5. **`5` is unconditional.** It sets `motion_mode = START` every time; the
   `start_prev_time` guard only rate-limits the timer reset.
6. **`key_flag` stays `'4'`.** After a back-up recovery the 200 Hz loop
   keeps skipping `carStop()` until the next command. Harmless — it still
   zeroes the PWMs.
7. **A stale turn target can survive a fall.** The interrupt clears
   `setting_car_speed` in `STOP` but not `setting_turn_speed`, so a
   Bluetooth drive command issued straight out of `STOP` can pick up the
   old turn value. `STANDBY` is what clears it.
8. **The light show blocks `loop()`.** Serial input is still polled inside
   `rgbDelay()` and the balance interrupt keeps running, but
   `getDistance()`, `voltageMeasure()` and the mode logic do not run for
   the length of the effect.
9. **`IRREMOTE` is unreachable.** See §7.
