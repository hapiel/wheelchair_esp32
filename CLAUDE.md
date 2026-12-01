# Wheelchair control

Wireless control for a motorized wheelchair that a performer sits in on stage.
**A person may sit in this chair: the safety rules below are non-negotiable.**

```
Chataigne (laptop) --USB serial, text lines--> dongle --ESP-NOW--> receiver --> 2x BTS7960 --> motors
                   <--status lines------------        <--status---
```

## Layout

One PlatformIO project, two boards:

| Path | What |
|---|---|
| `platformio.ini` | shared `[env]`, plus `receiver`, `receiver_ota_ap`, `receiver_ota_wifi`, `dongle` |
| `lib/protocol/protocol.h` | **single source of truth** for the radio protocol: packet structs, CRC, channel, timeouts, pairing key. Both firmwares include it; after changing it, upload **both** boards. Bump `PROTOCOL_VERSION` when a packet layout changes. |
| `lib/protocol/espnow_radio.h` | shared radio setup used by both boards: station mode, fixed channel, **long-range (LR) mode**, max TX power, power save off. Both ends must match, so upload **both** boards after changing it. |
| `src/receiver/main.cpp` | chair: ESP-NOW receive, packet validation, pairing, show/maintenance modes |
| `src/receiver/drive.{h,cpp}` | chair: motors, failsafe, soft start, buzzer, power mode (D) and velocity mode (V, with fault detection). Transport-agnostic (`driveFeed()`), so ESP-NOW could be swapped for ExpressLRS/CRSF without touching it |
| `src/receiver/wheel_ctrl.{h,cpp}` | chair: closed loop for one wheel (feedforward + speed error + position error + integral); pure maths |
| `src/receiver/encoders.{h,cpp}` | chair: 2x AS5600 wheel encoders via TCA9548A mux, 200 Hz sampling task, unwrapped position, all speed estimators, odometry, telemetry queue |
| `src/receiver/commands.{h,cpp}` | chair: text commands relayed by the dongle (or typed on the chair's USB serial): `SET`, `GET`, `ZERO`, `TELEM`, `ENC`, `HELP`. New chair commands go here; no dongle update needed. |
| `src/receiver/config.{h,cpp}` | chair: settings in NVS (`wheel_d`, `enc_ratio`, `track`, `enc_dir_l/r`, `filter`, filter parameters); `SET`/`GET` and the maintenance page |
| `src/dongle/main.cpp` | dongle: serial parser for its own commands, 50 Hz ESP-NOW sender, relay of all other lines to the chair, display, pairing button |
| `boards/dongles3.json` | T-Dongle-S3 board definition (from LilyGO's repo) |
| `scripts/build_info.py` | pre-build script: generates `include/build_info.h` (build time + git revision, not committed). Shown in the chair's boot log and maintenance page, and in the dongle's `INFO` output, to check which firmware a board runs. |
| `tools/wheelchair_serial.py` | pyserial test driver (`drive`, `sweep`, `dropout`, `monitor`, `pair`, `info`, `steps`, `cmd`; `--log x.csv` records encoder telemetry) |
| `tools/encoder_eval.py` | analyses a telemetry CSV: scores the speed estimators against a zero-lag reference, magnet error, distance/odometry, plots. Contains a copy of the estimators in `encoders.cpp`; keep them in sync. |
| `motion_plan.md` | plan for closed-loop speed control and moves (phase 1 = encoders/telemetry is implemented) |
| `tools/osc_bridge.py` | OSC -> serial bridge: listens on UDP 8000 for the original `/car/drive`, `/car/heartbeat`, `/car/beep` messages and forwards them one-to-one as `D` / `H` / `B` lines. Never generates heartbeats itself. |
| `tools/voice.py` | offline voice control (Vosk, fixed vocabulary, free): phrases -> regex intents -> `V`/`STOP` moves ended on the chair's odometry; sends `H` itself while running. `"stop"` acts on the partial result. `sim` = simulated chair, `--type` = typed phrases. Owns the serial port (run instead of Chataigne). Phrase list in its docstring. |
| `tools/test_voice.py` | tests for `voice.py`: phrase parser + moves against the simulated chair, no hardware needed. Run after changing the parser. |
| `plan.md` | hardware and wiring |

## Environments and uploading

| Env | Board | Upload |
|---|---|---|
| `receiver` | ESP32 DevKit V1 on the chair | `pio run -e receiver -t upload` |
| `receiver_ota_ap` | same, over WiFi (chair in maintenance mode, PC on `wheelchair-setup` WiFi) | `pio run -e receiver_ota_ap -t upload` |
| `receiver_ota_wifi` | same, over your normal WiFi (chair in maintenance mode joins the network saved on its page) | `pio run -e receiver_ota_wifi -t upload` |
| `dongle` | LilyGO T-Dongle-S3 (ESP32-S3, ST7735 80x160) on the laptop | `pio run -e dongle -t upload` |

`upload_port` / `monitor_port` are commented-out placeholders in `platformio.ini`;
fill in the COM ports so the wrong board can't be picked. `pio run` builds both.
Monitor: `pio device monitor -e receiver` / `-e dongle`.

## Safety requirements

1. **Failsafe**: the receiver stops the motors if no valid packet arrives within 150 ms (`LINK_TIMEOUT_MS`).
2. **Both heartbeats required**: the chair only drives while ESP-NOW packets are fresh **and** their
   `CTRL_FLAG_LAPTOP_LIVE` flag is set. The dongle sets that flag only while the laptop sent a valid
   `D`/`H` line within 200 ms (`SERIAL_TIMEOUT_MS`). When either heartbeat drops out, the chair stops;
   when both are back, it drives again with a soft-start ramp that depends on how long the loss lasted (under 0.5 s: 0.1 s ramp, under 1 s: 0.3 s, longer or first start: 3 s; constants in `drive.cpp`). No re-arm step.
3. **Validate packets**: type, version, CRC16, sender MAC (only the paired dongle) and sequence number
   (duplicates/out-of-order dropped; any seq accepted after a dropout so a dongle reboot recovers).
   Invalid packets are ignored. Invalid serial lines are ignored and do not count as heartbeat.
4. **Dongle heartbeat**: the dongle sends ControlPackets continuously at 50 Hz. With the laptop silent
   it keeps sending, with zero speeds and the live flag cleared.
5. **Hardware kill switch** on the chair drives the BTS7960 enable pins, independent of software.

6. **Velocity mode (V) faults**: an unhealthy encoder, a wheel that stays `max_err` behind its target for 1 s,
   or a wheel moving against its target for 0.2 s stops the chair (latched; only `STOP`, `V 0 0` or `D`
   re-arm it, a `V` asking for motion is refused, so a stream of V lines can't restart it over and over).
   A wheel at full power that falls behind first makes both wheel targets scale down together (path keeps
   its shape); the faults are the last resort.
   At `V 0 0` the motors are released once the chair stands still, so it never fights a push.
   Mode switching: the last of `D` (power) and `V`/`STOP` (velocity) wins; the dongle marks each new `D`
   line (`driveId`), so Chataigne must send `D` only on change if it uses `V`.

Never weaken these. Motors must default to stopped at boot, on any timeout, before OTA, and in
maintenance mode.

## Chair modes

- **Show mode** (every power-on): ESP-NOW only on fixed channel `ESPNOW_CHANNEL` in long-range mode, no AP, WiFi power save off.
  LED: on = driving, fast blink = radio OK but laptop not live, off = no radio link.
- **Maintenance mode**: hold the chair's BOOT button 1 s while running, or send `SETUP` to the dongle. Motors locked; the chair opens
  WiFi AP `wheelchair-setup` (password `wheelchair`), captive portal (the page opens by itself after joining; also http://wheelchair.local/ or http://192.168.4.1/) with chair/dongle
  MACs, manual MAC entry, forget pairing, settings, OTA (`/update`), and a WiFi network to join. In maintenance mode only,
  the chair also joins that network (AP stays up), so the laptop can flash it via `wheelchair.local` and keep internet.
  Show mode never joins a network (a router dictates the channel; LR mode can't talk to it). After an OTA the chair reboots into show mode. Back to show mode: hold BOOT 1 s, the web
  page button, or power-cycle (power-on always boots show mode).

## Pairing

No MAC typing needed. Stored in flash (NVS) on both boards.

1. On the dongle: hold its button 1 s (or send `PAIR`). Display shows `PAIRING...` for 15 s.
2. Power-cycle the chair. It accepts pairing only in the first 30 s after power-on, and beeps when paired.

Fallback: type the dongle MAC (shown by `INFO`) into the maintenance page; the dongle still has to be
paired via step 1 to learn the chair's MAC.

## Serial protocol (laptop -> dongle)

USB CDC (baud rate irrelevant). One command per line, `\n` (or `\r\n`). Fields separated by spaces or commas.

| Line | Meaning |
|---|---|
| `D <x> <y>` | drive, joystick order, floats -1..1: x = turn (positive = clockwise), y = forward (`left = y + x`, `right = y - x`). Counts as heartbeat. |
| `H` | heartbeat only; keeps the last `D` values |
| `B <ms>` | beep the chair buzzer, 0..5000 ms |
| `PAIR` / `FORGET` / `INFO` | pairing / show MACs and state |
| `SETUP` | reboot the paired chair into maintenance mode (motors locked, `wheelchair-setup` WiFi). It cannot be undone from the laptop. |
| `V <m/s> <deg/s>` | (relayed) velocity mode: forward speed and turn rate (clockwise positive), closed loop per wheel on the encoders. Followed as given, no acceleration limit on the chair (only the soft start after a dropout): shape speed changes in the sender (Chataigne; the Python tools ramp with `--accel`). Kept until the next `V`, `STOP` or `D`. Needs the `H` heartbeat like D. Send only on change. |
| `STOP` | (relayed) velocity mode, stop at once (`V 0 0`, no ramp) |
| anything else | **relayed to the chair** (resent until answered, executed exactly once); the chair's reply lines are printed as-is. Never counts as heartbeat. Chair commands: |
| `SET <key> <value>` / `GET [key]` | change / show chair settings (stored in the chair's flash). `SET filter pll` also takes the filter name. Reply: `config <key> <value>`. |
| `ZERO` | reset odometry (x, y, heading, per-wheel distance) |
| `TELEM off\|on\|fast` | encoder telemetry at 100 / 200 Hz: `tel <pkt> <t_us> <count_l> <count_r> <speed_l mm/s> <speed_r mm/s> <out_l> <out_r> <flags>` |
| `ENC` / `HELP` | encoder state / list of chair commands |

Only `D`, `H`, `B`, `PAIR`, `FORGET`, `INFO`, `SETUP` are handled by the dongle itself (a malformed one gets
`error bad command`); so adding chair commands only needs a chair update (possible over WiFi, see maintenance mode).

Send `D` (or `H`) at **50 Hz**; anything slower than every 200 ms stops the chair.

Dongle -> laptop, every 250 ms and on change: `chair 0|1`, `laptop 0|1`, `driving 0|1`, `enc 0|1` (both encoders healthy),
`temp <C>` (dongle chip temperature). While the chair is connected, 20 Hz: `odom <x m> <y m> <heading deg>`,
`vel <m/s> <deg/s>`, `wheels <left m/s> <right m/s>`, `dist <left m> <right m>` (x forward / y right of the pose at
`ZERO`, heading clockwise positive and not wrapped). These are measured whether or not the chair is driving, so pushing it shows up.
Also `mode power|velocity` and `fault <n>` (velocity mode stopped the chair; with an `error chair stopped: ...` line).
Plus `config ...`, `info ...` and `error ...` lines.

### Chataigne setup

1. Add a **Serial** module, pick the dongle's port. Protocol **Lines**; Message Structure space separated,
   with *First value is the name* on, so `chair`, `laptop`, `driving` appear as values.
2. Add **Custom Variables** `x` (turn) and `y` (forward) (float, -1..1) and drive them from your cues/mappings.
3. Add a **Metronome** module at **50 Hz**.
4. Add an action triggered by the Metronome's *Tick*, with a Serial consequence **Send values as string**:
   Prefix `D `, Separator ` ` (space), Append NL on, two values linked to `x` and `y` (in that order).
   (Result: `D -0.1 0.25\n` every 20 ms; this is both the drive command and the heartbeat.)
5. Beep: a consequence **Send string** `B 200` (Append NL on).

Check with the dongle display: `Laptop: live` while Chataigne runs.

## Testing checklist (wheels off the ground first)

1. Upload both, `INFO` on the dongle, pair (see above). Display: `Chair: connected`.
2. `python tools/wheelchair_serial.py COMx drive`: each arrow drives the correct wheel/direction.
3. `... dropout`: chair reports `driving=0` within ~0.5 s of the laptop going silent.
4. Unplug the dongle / power it off while driving: chair stops (beeps), LED off.
5. Hardware kill switch: with commands still arriving, both motors stop.
6. Maintenance mode: hold BOOT 1 s, join `wheelchair-setup`, open http://192.168.4.1/, OTA works.
7. Encoders: see "Phase 1 tests" in `motion_plan.md`.
