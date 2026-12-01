# Motion control plan (encoders, speed control, moves)

Status: **phase 2 implemented, not yet tested on the chair** (`V`, `STOP`, per-wheel position-tracking
loops in `drive.cpp` / `wheel_ctrl.cpp`, settings `ff_*`, `kv`, `kx`, `ki`, `max_err`; no acceleration limits on the chair, the sender shapes V;
tools `drive --velocity`, `vsteps`). Phase 1 tested and calibrated. Previously: **phase 1 implemented** (encoders, odometry, settings, telemetry, `tools/encoder_eval.py`); not yet tested on the chair. Phases 2-4 not started.

## Goal

Next to today's `D` (raw motor power), control the chair in physical units:

- live: "drive at 1 m/s while turning 20 deg/s"
- moves: "drive 1 m", "turn 90 deg", "drive an arc / circle", with the speed changeable while the move runs.

All existing safety rules stay as they are: both heartbeats are required in **every** mode, and the
150 ms failsafe and the hardware kill switch are unchanged.

## Hardware (from `ref/Blink.ino`)

- 2x AS5600 (12-bit **magnetic** absolute angle, 4096 counts/rev) behind a TCA9548A I2C mux (0x70), mux channels 0 and 1.
- I2C on GPIO21 (SDA) / GPIO22 (SCL) of the receiver board. Mux channel 0 = left wheel, 1 = right wheel.
- Gear: the encoder turns 2x per wheel turn (`enc_ratio 2`). Wheel diameter 0.285 m (`wheel_d`).
  Track width (distance between the drive wheels) 0.537 m measured with the chair fully unfolded; `track` calibrated to 0.5397 with 10 on-the-spot turns (tyre scrub).
- Top speed at full power about 6 km/h = 1.67 m/s. No firmware speed cap.
  - 8192 counts per wheel turn, circumference 0.895 m, so **0.11 mm per count**.
  - At 2 m/s the encoder turns about 16 deg per 10 ms. Unwrapping (counting the 360->0 wraps) is safe up to more than 10 m/s at 100 Hz.

## Review of the reference filter

What `Blink.ino` does: raw speed = angle difference / dt, then an adaptive notch at (encoder freq / 2) = wheel
rotation frequency, then a 10-sample moving average. Position = the integral of that filtered speed.

| Issue | Effect | Fix |
|---|---|---|
| Position integrated from *filtered* speed | drift (the notch coefficients change every sample, so its gain is not exactly 1) + lag | position = **raw unwrapped counts**. Exact: no drift, no lag, no filter needed. Magnet wobble is periodic and cancels out every turn. |
| 10-sample moving average @ 100 Hz | ~50 ms delay | use a low-latency estimator (PLL, see below) |
| Notch at very low frequencies (0.1–2 Hz) with Q=5 | slow settling, ringing when speed changes | find out where the ripple really is first (spectrum tool below); calibrate it away instead of notching it out |
| `readAngle()` returns 0 on an I2C error | huge fake speed spike, and in closed loop a runaway risk | check every I2C transfer; skip the sample on error; several errors in a row = encoder fault = stop |
| `delay(10)`, blocking loop | n/a in our firmware | sample in its own FreeRTOS task at a fixed rate |

## Speed estimators (all run in parallel, one selectable)

Each sample computes every estimator. `SET filter <name>` picks which one drives the controller.
Telemetry streams all of them at once, so you can compare them on a single recording.

| Name | What | Expected |
|---|---|---|
| `raw` | count difference / dt | no lag, noisy (±1 count = ±0.011 m/s @ 100 Hz) |
| `ref` | your friend's notch + moving average, ported 1:1 | baseline for comparison |
| `ema` | first-order low-pass, time constant `ema_tau` | simple, lag = tau |
| `window` | (pos now − pos N samples ago) / (N·dt) | lag N·dt/2, very robust |
| `pll` | tracking loop (alpha-beta) on position, bandwidth `pll_bw` Hz | **my recommendation**: low lag, low noise, no drift, standard for encoders |

Later, optionally: a **runout table**. Spin each wheel at constant speed once and record the position error
against the encoder angle (64 bins). The table is then subtracted from every reading. This removes the magnet
wobble at the source with zero lag, so the notch is no longer needed.

## Control structure (chair firmware)

```
serial cmd -> dongle -> ESP-NOW (state, 50 Hz) -> receiver
  motion layer   : V mode (v, w + accel limits)  |  MOVE mode (trapezoid profile, closed loop on odometry)
  kinematics     : vL = v + w·track/2,  vR = v − w·track/2    (w positive = clockwise, same as steering today)
                   if a wheel would exceed max speed, both are scaled down so the curve stays the same
  wheel control  : per wheel, PWM = feedforward(v_target) + PI(v_target − v_measured), 100 Hz
                   (moves add a P-only correction on distance/heading error to the v, w targets)
  safety layer   : drive.cpp failsafe / heartbeats / soft start (unchanged), plus the new encoder checks
  motors
```

Why feedback at all: in open loop (PWM only), the speed for a given PWM varies with battery voltage, the
performer's weight, the floor and motor differences, easily 20–30 %. A straight line also curves when one motor is
stronger. Feedforward does most of the work (a fast, noise-free initial guess). A per-wheel **PI** removes the
remaining error: I = exact speed and equal wheels. The **D** term is not needed; it would amplify encoder noise.
For moves, the target speed follows a trapezoid profile. A small P correction on the remaining distance and the
heading error makes the chair end within a few mm.

Why v + w (m/s, deg/s): this is the standard model for a two-wheel-drive chair. It works at v=0 (turning on the
spot), and circles are simply v and w together (radius = v / w). Specifying a radius instead would be undefined
when turning on the spot.

## Command list (laptop -> dongle serial)

### Heartbeat and live control
Chataigne's Metronome sends `H` at 50 Hz. `D` / `V` are sent only when a value changes; the dongle repeats
the last state every 20 ms. (`D`/`V` also count as heartbeat, so sending them at 50 Hz still works.)

| Line | Meaning |
|---|---|
| `H` | heartbeat; keeps the current mode/move running |
| `D <x> <y>` | **unchanged**: raw motor power -1..1 in joystick order (x = turn, y = forward), no encoders needed (fallback mode). Cancels a running move. |
| `V <m/s> <deg/s>` | closed-loop velocity. Ramped by the accel limits. Cancels a running move. |
| `STOP` | decelerate to 0 at max decel and cancel any move (live mode with v=w=0) |

### Moves (one-shot; heartbeat `H` must keep coming at 50 Hz while it runs)
Positive degrees = clockwise (right).
| Line | Meaning |
|---|---|
| `MOVE <m>` | straight; negative = backwards |
| `TURN <deg>` | rotate on the spot; positive = clockwise (right) |
| `ARC <m> <deg>` | drive m along the path while turning deg; both finish together (a true arc) |
| `CIRCLE <radius m> <deg>` | convenience form, turned into `ARC` by the dongle (arc length = radius · deg in radians) |
| `LIMIT <m/s> <deg/s>` | max speed for moves; **may be changed during a move** (re-planned smoothly). `LIMIT 0 0` = brake to standstill and wait (pause) |
| `ACCEL <m/s²> <deg/s²>` | accel/decel limits, used for moves and for `V` |

A new move replaces the running one. A `D` or `V` line cancels a running move.

### Odometry and config
| Line | Meaning |
|---|---|
| `ZERO` | reset odometry x / y / heading to 0 |
| `SET <key> <value>` / `GET [key]` | config stored in the chair's flash (NVS), e.g. `wheel_d 0.285`, `enc_ratio 2`, `track 0.537`, `filter pll`, `pll_bw 8`, `ema_tau 0.05`, `kp`, `ki`, `kp_pos`, `kp_head`. Also shown and editable on the maintenance page. |
| `CAL DIST <measured m>` | after `MOVE`, enter the measured distance; corrects `wheel_d` |
| `CAL TURN <measured deg>` | after `TURN 360` (or 3600), corrects `track` |
| `CAL FF` | wheels off the ground: PWM sweep; fits feedforward per wheel |
| `TELEM <off\|on\|fast>` | stream encoder telemetry (all estimators) for filter comparison |

### Status lines (dongle -> laptop), in addition to today's
| Line | Meaning |
|---|---|
| `odom <x m> <y m> <heading deg>` | 20 Hz, also while not driving (so a push is measured) |
| `dist <left m> <right m>` | 20 Hz, per wheel since `ZERO` |
| `vel <v m/s> <w deg/s>` | measured |
| `wheels <vL> <vR>` | measured wheel speeds, m/s |
| `move <id> running\|paused\|done\|cancelled` | on change, so Chataigne can trigger the next cue on `done` |
| `enc 0\|1` | encoder health |
| `mode power\|velocity\|move\|idle` | on change |

## Radio protocol (PROTOCOL_VERSION 1 -> 2, upload both boards)

The existing **state-based** design stays: the dongle sends its whole current state every 20 ms, so a lost
packet doesn't matter (same trick as `beepId`).

- `ControlPacket` v2: `mode` (power/velocity/move), `a`, `b` (float: throttle/steering, or v/w, or
  distance/angle), `moveId` (receiver starts a new move only when this changes, so a resend can't repeat a move),
  `limitV`, `limitW`, `accV`, `accW`, `flags`, `beepId/beepMs`, `seq`, `crc`. About 40 bytes (max 250).
- `StatusPacket` v2: adds odometry, measured v/w, wheel speeds, `moveId` + move state, encoder health.
- Text relay (implemented): every serial line the dongle doesn't handle itself (`D`, `H`, `B`, pairing,
  `SETUP`) is sent to the chair as text, resent until answered, executed once (`msgId`). The chair replies with
  text lines. So `SET`/`GET`/`ZERO`/`TELEM` and later `V`/`MOVE`/`TURN`/... are parsed on the chair
  (`src/receiver/commands.cpp`) and need no dongle update. Live `V` goes the same way; the heartbeat stays `H`.
- `TelemetryPacket`: 4 samples per packet at 50 Hz (= 200 Hz data), only while `TELEM` is on.

## Safety additions (new; the existing rules are unchanged)

1. Encoder fault (I2C error streak, a reading that jumps impossibly between samples, mux missing) -> closed-loop
   modes stop the chair and report `enc 0` + `error`. `D` mode still works.
2. **Stall / runaway check**: high PWM but almost no measured motion for more than 0.5 s (encoder fell off,
   wheel blocked) -> stop + error. The PI integrator is clamped.
3. No firmware speed cap (the chair tops out at about 1.67 m/s anyway). The accel limits from `ACCEL` always apply.
4. Heartbeat loss during a move: the chair stops at once and the move is **paused**. Odometry keeps counting
   (so a push or coasting is accounted for). When both heartbeats are back, the remaining distance/angle continues,
   with the usual soft-start ramp. A new move, `D`, `V` or `STOP` cancels the paused move.
5. Soft start after dropouts stays, now applied to the target speed.

## Testing which estimator is best (`tools/encoder_eval.py`)

Truth for speed: the raw position is exact. Offline, a **zero-phase** (forward-backward) filter of it gives a
speed reference with no lag. Each real-time estimator is scored against that reference:

- **noise**: RMS error at constant speed
- **lag**: time shift (cross-correlation) at speed steps
- **ripple spectrum** (FFT): shows whether the wobble is once per encoder turn or once per wheel turn, so you know what
  the notch (or the runout table) should target

Procedure:
1. `TELEM fast`, wheels off the ground, `D` steps (0 -> 0.3 -> 0.6 -> 0 -> −0.3) and constant speeds. The tool records a CSV,
   plots all estimators on top of each other, and prints a score table.
2. Distance (independent of the filter): push the chair by hand along a 5 m tape, compare odometry; repeat 3x.
3. Heading: `TURN 3600` (10 turns), compare with a floor mark -> `CAL TURN`.
   (Phase 1 has no `TURN` yet: turn the chair 10x by hand, or use `D 0 0.3`, and compare the odometry heading.)
4. Closed loop: `MOVE 1`, `TURN 90`, `CIRCLE 1 360`, measure the end positions.

Telemetry goes over ESP-NOW (works on the floor). For bench work the chair's USB serial also prints it
(Teleplot / Serial Plotter format).

## Firmware modules (new/changed)

| File | Functions |
|---|---|
| `src/receiver/encoders.{h,cpp}` | `encodersBegin()`, sampling task (200 Hz), `encoderRead(side)` -> counts, distance m, speed for every estimator, health flags; `encodersZero()` |
| `src/receiver/odometry.{h,cpp}` | `odomUpdate()`, `odomGet(x,y,heading,v,w)`, `odomReset()` |
| `src/receiver/motion.{h,cpp}` | `motionSetVelocity(v,w)`, `motionStartMove(id,dist,angle)`, `motionSetLimits()`, `motionStop()`, `motionUpdate()` -> wheel targets, move state |
| `src/receiver/wheel_ctrl.{h,cpp}` | per-wheel feedforward + PI, `wheelCtrlUpdate(targetL,targetR)` -> PWM; stall detection |
| `src/receiver/config.{h,cpp}` | NVS-backed settings with defaults (`wheel_d` etc.); used by the maintenance page too |
| `src/receiver/drive.cpp` | keeps the failsafe/heartbeat/soft-start; gets a mode switch: power (today) or closed loop |
| `lib/protocol/protocol.h` | v2 packets (see above) |
| `src/dongle/main.cpp` | new serial commands, `moveId` counter, config resend/ack, new status lines, display shows mode + odometry |
| `tools/wheelchair_serial.py` | `move`, `turn`, `circle`, `telem` (CSV logging) subcommands |
| `tools/encoder_eval.py` | analysis + plots (above) |

## Phases

1. **Encoders + telemetry + eval tool**: done, tested, calibrated (2026-12-01).
2. **Wheel speed control + `V`**: done, tested wheels-off-ground and driving on the floor (2026-12-01).
   Differences from the plan above: no acceleration limits on the chair (the sender shapes `V`; the
   Python tools ramp with `--accel`), saturation scaling instead of faulting, faults re-arm only from
   standstill. Calibration was done with the Python `turn` / `straight` tools, not `CAL` commands.
   Still to do: the safety checklist in velocity mode (laptop dropout with `p`, dongle unplugged,
   kill switch), and optionally `vsteps` on the floor with someone in the chair to tune `ff_*`.
3. **Moves: not started (next).** See the note below.
4. Optional: runout table (not needed: magnet error < 1 mm), gyro for heading (see advice).

### Note for phase 3 (moves on the chair)

Until then there is no `MOVE` / `TURN` / `ARC` command on the chair. Workarounds that exist today:
- `python tools/wheelchair_serial.py COM6 turn --rate 36 --turns 0.25` turns 90 deg (laptop-side loop on
  the chair's odometry); `straight --distance 1` drives 1 m. Both stop to within a few degrees / cm.
- `tools/voice.py` does turns, distances, circles and squares via `V` + odometry on the laptop.
- From Chataigne: only timed `V` (e.g. `V 0 45` for 2 s = about 90 deg), no feedback, so less exact.

What phase 3 adds: the move runs **on the chair** at 200 Hz against its own odometry, so it ends
exactly (no laptop/radio delay), keeps the path shape, and reports `move <id> running|paused|done|cancelled`
so Chataigne can chain cues. Decisions already made (see Decisions): heartbeat loss pauses the move and
it continues afterwards; positive degrees = clockwise. Open points to settle when starting:
- the chair has no acceleration limits now, so a move needs its own speed profile: give each move a
  speed (and maybe acceleration) argument, or reuse `LIMIT` / `ACCEL` as move-only settings;
- how `V`/`D` and moves interact (a new `V`/`D` cancels the move, as planned);
- whether to add the gyro first, since loaded turns come out about 1-2 % short on wheel odometry alone.

## Phase 1 tests

Upload **both** boards (protocol v2; a board on the old firmware is ignored, so the chair just won't drive).
`pip install numpy matplotlib`. Below, `ws` = `python tools/wheelchair_serial.py auto`.

1. **Boot log** (`pio device monitor -e receiver`): `Encoders: left: magnet OK, count ..., right: magnet OK ...`.
   "NO MAGNET" / "magnet too weak/strong" = sensor mounting; "multiplexer not found" = I2C wiring.
2. **Settings**: `ws cmd GET` lists 9 `config` lines. The maintenance page shows the same, editable.
3. **Direction and left/right**: `ws monitor`, turn only the left wheel forward by hand: `wheels` left goes positive and
   `dist` left goes up, right stays 0. Same for the right. If a sign is wrong: `ws cmd SET enc_dir_l -1` (or `_r`).
4. **Gear ratio**: mark the tyre, `ws cmd ZERO`, turn one wheel exactly 10 turns by hand: `dist` = 8.95 m
   (10 x pi x 0.285). Exactly double or half = wrong `enc_ratio`.
5. **Filters, wheels off the ground**: `ws steps --log steps.csv --max 0.3`, then `python tools/encoder_eval.py steps.csv --tune`.
   Look at: the score table, the `Check` line (chair vs offline copy, should be ~1 mm/s), lost packets / failed reads
   (should be ~0), the magnet error, and the plots (zoom into a step).
6. **Filters, on the floor** (the realistic case, with load and floor vibration): someone in the chair,
   `ws drive --log floor.csv`, drive some starts/stops/turns, then evaluate. Pick a filter and its setting
   with `--tune`, then set it: `ws cmd SET filter pll`, `ws cmd SET pll_bw 10`.
7. **Distance**: `ZERO`, push the chair straight along a 5 m tape. `odom` x should be ~5.00, y ~0, heading ~0.
   Repeat 3x. Consistently off: `wheel_d` new = old x real / measured.
8. **Heading**: `ZERO`, turn the chair on the spot 10 full turns (by hand or slowly with `D 0 0.2`) back to a floor mark.
   `odom` heading should be 3600. Consistently off: `track` new = old x measured heading / 3600.
9. **Radio still fine with telemetry on**: `ws dropout --log dropout.csv` still passes, and `encoder_eval` reports few lost packets.
10. **Chataigne**: the `odom`, `vel`, `wheels`, `dist` values update about 20x per second, also when pushing the chair.

Send me the console output of steps 5-8 and the CSV files; then we pick the filter and start phase 2.

## Advice

- **Gyro for heading**: wheel odometry measures distance well but heading poorly (tyres scrub during turns, and a
  wheel slipping 1 cm changes the heading by about 1 deg). A cheap IMU (e.g. BNO085) on the same I2C mux makes `TURN 90` and
  heading much more accurate and is drift-free over the length of a show. Recommended if turns must land exactly.
- Odometry drift accumulates over a whole show (a few % of distance, several deg per turn). Relative moves
  (`MOVE`/`TURN`) are fine; absolute "go to x,y on stage" would need re-zeroing on a floor mark. I've left `GOTO` out.

## Decisions

- Encoder turns 2x per wheel turn; wheel 0.285 m; track 0.537 m measured, 0.5397 calibrated; mux 0 = left, 1 = right, I2C on GPIO21/22.
- Top speed about 1.67 m/s (6 km/h); no firmware speed cap.
- Heartbeat loss during a move: pause and continue (not abort).
- Chataigne: Metronome sends `H` at 50 Hz; `D`/`V` only on value change.
- Positive degrees = clockwise.
- Control: feedforward + PI per wheel; P on position/heading for moves; no D term.
