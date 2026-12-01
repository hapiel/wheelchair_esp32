#!/usr/bin/env python3
"""Test driver for the wheelchair dongle (laptop -> USB serial -> dongle -> ESP-NOW -> chair).

Requires pyserial:  pip install pyserial

    python tools/wheelchair_serial.py COM7 monitor     # just show what the dongle reports
    python tools/wheelchair_serial.py COM7 drive       # drive with the keyboard ("H" at 25 Hz, "D" only on change)
    python tools/wheelchair_serial.py COM7 sweep       # slow forward/back sine
    python tools/wheelchair_serial.py COM7 dropout     # test the laptop-heartbeat failsafe
    python tools/wheelchair_serial.py COM7 pair        # same as holding the dongle button 1 s
    python tools/wheelchair_serial.py COM7 info
    python tools/wheelchair_serial.py auto drive       # "auto" finds the dongle's port

Encoders (see motion_plan.md):
    python tools/wheelchair_serial.py auto steps --log steps.csv     # automatic power steps, logs telemetry
    python tools/wheelchair_serial.py auto monitor --log push.csv    # log while pushing the chair by hand
    python tools/wheelchair_serial.py auto drive --log drive.csv     # log while driving with the keyboard
    python tools/wheelchair_serial.py auto cmd GET                   # send any line, show the replies
    python tools/wheelchair_serial.py auto cmd SET wheel_d 0.29
    python tools/wheelchair_serial.py auto turn --rate 36             # 360 deg on the spot at 36 deg/s (10 s)
    python tools/wheelchair_serial.py auto turn --rate 90 --turns 3 --ccw --max 0.6
    python tools/wheelchair_serial.py auto straight --distance 3 --speed 0.3   # drive 3 m, then report

Velocity mode (V, speed control on the chair):
    python tools/wheelchair_serial.py auto drive --velocity          # arrows = 0.1 m/s / 15 deg/s steps
    python tools/wheelchair_serial.py auto drive --velocity --fine   # 100x finer: 0.001 m/s / 0.15 deg/s
    python tools/wheelchair_serial.py auto vsteps --log vsteps.csv   # automatic V steps for tuning
The chair follows V without a ramp; these tools ramp it (--accel m/s^2, --accel-w deg/s^2, 0 = steps).
Then analyse with:  python tools/encoder_eval.py steps.csv

--log turns on 200 Hz encoder telemetry and writes it to a CSV file, with the chair's settings
in the header. Speeds are scaled by --max (default 0.3). Test with the wheels off the ground first.

Serial protocol (see CLAUDE.md): text lines, e.g. "D -0.1 0.25\n" (x = turn, y = forward, -1..1),
"H\n" heartbeat, "B 200\n" beep. Send D or H at least every 200 ms or the chair stops.
"""

import argparse
import math
import sys
import threading
import time

import serial

SEND_INTERVAL_S = 0.02  # 50 Hz, well inside the dongle's 200 ms timeout (sweep / dropout)
HEARTBEAT_INTERVAL_S = 0.04  # 25 Hz "H" lines in drive mode
V_STEP = 0.1   # drive --velocity: m/s per arrow press (default; --v-step / --fine)
V_LIMIT = 1.7  # drive --velocity: arrows never go beyond this (about the chair's top speed), m/s
W_LIMIT = 360.0  # deg/s
V_RAMP_INTERVAL_S = 0.05  # while ramping, a new V line at most this often (20 Hz)
W_STEP = 15.0  # drive --velocity: deg/s per arrow press (default; --w-step / --fine)
FINE_FACTOR = 100  # drive --velocity --fine: steps this many times smaller


ESPRESSIF_USB_VID = 0x303A  # the T-Dongle-S3's native USB; the chair's ESP32 uses a different USB chip


def find_dongle_port():
    """Returns the dongle's serial port, or exits with a list of what was found."""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    matches = [p for p in ports if p.vid == ESPRESSIF_USB_VID]
    if len(matches) == 1:
        print(f"Found dongle on {matches[0].device}")
        return matches[0].device

    if matches:
        print("More than one possible dongle found; pass the port explicitly:")
    else:
        print("No dongle found (is it plugged in?). Serial ports on this PC:")
    for p in matches or ports:
        print(f"  {p.device}  {p.description}")
    sys.exit(1)


class Dongle:
    def __init__(self, port):
        if port is None or port.lower() == "auto":
            port = find_dongle_port()
        self.port = port
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.status = {
            "chair": "?", "laptop": "?", "driving": "?", "enc": "?",
            "odom": "?", "vel": "?", "wheels": "?", "dist": "?", "mode": "?", "fault": "?", "temp": "?",
        }
        self.config = {}  # chair settings, from "config <key> <value...>" lines
        self.lock = threading.Lock()
        self.running = True
        self.on_message = lambda line: print(line)
        self.on_telemetry = None  # called with the fields of each "tel" line
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        while self.running:
            try:
                raw = self.ser.readline()
            except serial.SerialException:
                break
            line = raw.decode(errors="replace").strip()
            if not line:
                continue
            name, _, value = line.partition(" ")
            if name == "tel":
                if self.on_telemetry is not None:
                    self.on_telemetry(value.split())
            elif name in self.status:
                with self.lock:
                    self.status[name] = value
            else:
                if name == "config":
                    key, _, val = value.partition(" ")
                    with self.lock:
                        self.config[key] = val
                self.on_message(line)

    def send(self, line):
        self.ser.write((line + "\n").encode())

    def drive(self, throttle, steering):
        # The D line is in joystick order: x (turn) first, then y (forward).
        self.send(f"D {steering:.3f} {throttle:.3f}")

    def status_text(self):
        with self.lock:
            s = dict(self.status)
        return (
            f"chair={s['chair']} laptop={s['laptop']} driving={s['driving']} enc={s['enc']} mode={s['mode']} "
            f"wheels=[{s['wheels']}] odom=[{s['odom']}]"
        )

    def close(self):
        self.running = False
        self.ser.close()


class TelemetryLog:
    """Writes "tel" lines to a CSV file, with the chair's settings in the header."""

    COLUMNS = ("pkt_seq,t_us,count_l,count_r,speed_l_mm_s,speed_r_mm_s,out_l,out_r,flags,"
               "target_l_mm_s,target_r_mm_s")

    def __init__(self, dongle, path):
        self.dongle = dongle
        self.path = path
        self.rows = 0
        self.lock = threading.Lock()

        # Settings first, so the analysis uses the same wheel size, filter etc.
        dongle.send("GET")
        deadline = time.monotonic() + 3.0
        seen, quiet_since = 0, time.monotonic()
        while time.monotonic() < deadline:
            if len(dongle.config) != seen:
                seen, quiet_since = len(dongle.config), time.monotonic()
            elif seen and time.monotonic() - quiet_since > 0.4:
                break  # all settings arrived
            time.sleep(0.05)
        if not dongle.config:
            print("WARNING: chair did not report its settings; the analysis will use defaults.")

        self.file = open(path, "w", newline="")
        self.file.write(f"# wheelchair encoder telemetry, recorded {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        with dongle.lock:
            for key, value in dongle.config.items():
                self.file.write(f"# config {key} {value}\n")
        self.file.write(self.COLUMNS + "\n")
        dongle.on_telemetry = self._row
        dongle.send("TELEM fast")
        print(f"Logging 200 Hz telemetry to {path}")

    def _row(self, fields):
        if len(fields) != 11:
            return
        with self.lock:
            self.file.write(",".join(fields) + "\n")
            self.rows += 1

    def note(self, text):
        """Adds a comment line, e.g. the command that was just sent."""
        with self.lock:
            self.file.write(f"# note {text}\n")

    def close(self):
        self.dongle.send("TELEM off")
        time.sleep(0.2)
        self.dongle.on_telemetry = None
        with self.lock:
            self.file.close()
        print(f"\nWrote {self.rows} samples ({self.rows / 200:.1f} s) to {self.path}")
        print(f"Analyse with:  python tools/encoder_eval.py {self.path}")


def quiet_printer():
    """Message handler for streaming V: hides "ok" replies and repeats of the same line (after a
    fault the chair refuses every V until STOP / V 0 0, which would otherwise flood the screen)."""
    last = [None]

    def show(line):
        if line.startswith("ok ") or line == last[0]:
            return
        last[0] = line
        print("\n" + line)

    return show


class VRamp:
    """Sends V lines, ramping towards the wanted speed / turn rate at --accel / --accel-w.
    The chair itself follows V without any ramp, so the shaping lives here (Chataigne can do
    its own). Speed and turn rate arrive at the same moment, so curves keep their shape.
    accel 0 = jump straight to the target."""

    def __init__(self, dongle, accel, accel_w):
        self.dongle = dongle
        self.accel = accel
        self.accel_w = accel_w
        self.v = self.w = 0.0            # what the chair was last told
        self.target_v = self.target_w = 0.0
        self.last = time.monotonic()
        self.last_sent = None
        self.last_send_time = 0.0

    def set(self, v, w):
        self.target_v, self.target_w = v, w

    def update(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        dv, dw = self.target_v - self.v, self.target_w - self.w
        if self.accel <= 0 or self.accel_w <= 0:
            frac = 1.0
        else:
            needed = max(abs(dv) / self.accel, abs(dw) / self.accel_w)
            frac = 1.0 if needed <= dt else dt / needed
        self.v += dv * frac
        self.w += dw * frac
        line = f"V {self.v:.4f} {self.w:.2f}"
        arrived = abs(self.target_v - self.v) < 1e-6 and abs(self.target_w - self.w) < 1e-6
        if line != self.last_sent and (arrived or now - self.last_send_time >= V_RAMP_INTERVAL_S):
            self.dongle.send(line)
            self.last_sent, self.last_send_time = line, now
        return self.v, self.w


def read_key():
    """Non-blocking key read. Returns a name like 'up', 'w', ' ', or None."""
    if sys.platform == "win32":
        import msvcrt

        if not msvcrt.kbhit():
            return None
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            return {"H": "up", "P": "down", "K": "left", "M": "right"}.get(msvcrt.getwch())
        return ch.lower()
    import select

    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1).lower()
    return None


def cmd_drive(dongle, args):
    print("Arrows/WASD: change speed   space: stop   b: beep   p: pause sending (simulate laptop dropout)   q: quit")
    v_step = args.v_step or (V_STEP / FINE_FACTOR if args.fine else V_STEP)
    w_step = args.w_step or (W_STEP / FINE_FACTOR if args.fine else W_STEP)
    if args.velocity:
        print(f"Velocity mode (V): up/down = {v_step:g} m/s steps, left/right = {w_step:g} deg/s steps "
              "(hold a key to repeat).")
    step = 0.1
    throttle = steering = 0.0
    presses_v = presses_w = 0  # velocity mode: arrow presses, so fine steps don't add up rounding errors
    max_v, max_w = round(V_LIMIT / v_step), round(W_LIMIT / w_step)
    paused = False
    sent = None  # last (throttle, steering) sent as a D / V line
    ramp = VRamp(dongle, args.accel, args.accel_w) if args.velocity else None
    dongle.on_message = quiet_printer()

    old_term = None
    if sys.platform != "win32":
        import termios
        import tty

        old_term = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)

    try:
        next_send = time.monotonic()
        while True:
            key = read_key()
            if key in ("up", "w"):
                throttle = min(1.0, throttle + step)
                presses_v = min(max_v, presses_v + 1)
            elif key in ("down", "s"):
                throttle = max(-1.0, throttle - step)
                presses_v = max(-max_v, presses_v - 1)
            elif key in ("left", "a"):
                steering = max(-1.0, steering - step)
                presses_w = max(-max_w, presses_w - 1)
            elif key in ("right", "d"):
                steering = min(1.0, steering + step)
                presses_w = min(max_w, presses_w + 1)
            elif key == " ":
                throttle = steering = 0.0
                presses_v = presses_w = 0
            elif key == "b":
                dongle.send("B 200")
            elif key == "p":
                paused = not paused
            elif key == "q":
                break

            # D / V only when the values change; H at 25 Hz keeps the heartbeat alive.
            wanted = (presses_v, presses_w) if args.velocity else (throttle, steering)
            if not paused and wanted != sent:
                if args.velocity:
                    ramp.set(presses_v * v_step, presses_w * w_step)
                else:
                    dongle.drive(throttle * args.max, steering * args.max)
                sent = wanted

            if ramp is not None and not paused:
                ramp.update()

            now = time.monotonic()
            if now >= next_send:
                next_send = now + HEARTBEAT_INTERVAL_S
                if not paused:
                    dongle.send("H")
                state = "PAUSED " if paused else "sending"
                if args.velocity:
                    cmd = (f"V {ramp.v:+.3f} m/s {ramp.w:+.1f} deg/s "
                           f"(-> {ramp.target_v:+.3f} {ramp.target_w:+.1f})")
                else:
                    cmd = f"T {throttle * args.max:+.2f}  S {steering * args.max:+.2f}"
                print(f"\r[{state}] {cmd}   {dongle.status_text()}   ", end="", flush=True)
            time.sleep(0.005)
    finally:
        dongle.drive(0, 0)
        if old_term is not None:
            import termios

            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_term)
        print()


def cmd_sweep(dongle, args):
    period = 4.0
    print(f"Sine sweep on throttle, amplitude {args.max}, {args.seconds} s. Ctrl+C stops.")
    start = time.monotonic()
    try:
        while (t := time.monotonic() - start) < args.seconds:
            throttle = args.max * math.sin(2 * math.pi * t / period)
            dongle.drive(throttle, 0)
            print(f"\rT {throttle:+.2f}   {dongle.status_text()}   ", end="", flush=True)
            time.sleep(SEND_INTERVAL_S)
    except KeyboardInterrupt:
        pass
    finally:
        dongle.drive(0, 0)
        print()


def cmd_dropout(dongle, args):
    """Drive gently, go silent, and check that the chair reports driving=0 in time."""
    throttle = args.max * 0.5
    print(f"3 cycles: 3 s sending throttle {throttle:+.2f}, then 2 s silent. Expect driving=0 within ~0.5 s of silence.")
    try:
        for cycle in range(1, 4):
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                dongle.drive(throttle, 0)
                print(f"\r[{cycle}] sending   {dongle.status_text()}   ", end="", flush=True)
                time.sleep(SEND_INTERVAL_S)

            silent_start = time.monotonic()
            stopped_after = None
            while time.monotonic() - silent_start < 2.0:
                if stopped_after is None and "driving=0" in dongle.status_text():
                    stopped_after = time.monotonic() - silent_start
                print(f"\r[{cycle}] SILENT    {dongle.status_text()}   ", end="", flush=True)
                time.sleep(0.02)
            if stopped_after is None:
                print(f"\n[{cycle}] FAIL: chair still reports driving after 2 s of silence!")
            else:
                print(f"\n[{cycle}] OK: dongle reported driving=0 after {stopped_after * 1000:.0f} ms")
    except KeyboardInterrupt:
        pass
    finally:
        dongle.drive(0, 0)


def cmd_steps(dongle, args):
    """Automatic power steps (wheels off the ground!) for comparing the speed filters."""
    m = args.max
    # (throttle, steering, seconds). steering only: left wheel forward, right backward.
    sequence = [
        (0, 0, 2), (0.5, 0, 4), (1.0, 0, 8), (0.5, 0, 3), (0, 0, 3),
        (-0.5, 0, 4), (0, 0, 3), (0, 0.5, 3), (0, 0, 3),
    ]
    total = sum(step[2] for step in sequence)
    print(f"WHEELS OFF THE GROUND. Power steps up to {m:.2f}, {total} s. Ctrl+C stops.")
    try:
        for throttle, steering, seconds in sequence:
            t, st = throttle * m, steering * m
            dongle.drive(t, st)
            if args.log_writer:
                args.log_writer.note(f"D {st:.3f} {t:.3f}")
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                dongle.send("H")
                print(f"\rforward {t:+.2f} turn {st:+.2f}   {dongle.status_text()}   ", end="", flush=True)
                time.sleep(SEND_INTERVAL_S)
    except KeyboardInterrupt:
        pass
    finally:
        dongle.drive(0, 0)
        print()


def read_odom(dongle):
    """(heading deg, turn rate deg/s) from the latest status lines, or None."""
    with dongle.lock:
        odom, vel = dongle.status["odom"], dongle.status["vel"]
    try:
        return float(odom.split()[2]), float(vel.split()[1])
    except (IndexError, ValueError):
        return None


def cmd_turn(dongle, args):
    """Test: turn on the spot at --rate deg/s until the chair's odometry says N full turns,
    then stop and report where the chair thinks it ended. Compare that with the real chair.

    Runs on the laptop: it measures the turn rate from the chair's status (20 Hz) and adjusts the
    motor power (PI loop) through the normal D/H stream, so all the chair's safety rules apply.
    The stop is only approximate; the reported final heading is what matters. (The real version,
    on the chair and much tighter, is phase 2/3 of motion_plan.md.)"""
    target = 360.0 * args.turns
    sign = -1 if args.ccw else 1
    rate_target = abs(args.rate)
    limit = args.max
    lead_s = 0.12  # status delay + reaction: stop this much early, based on the turn rate
    # PI on the turn rate (power per deg/s). The start guess is low on purpose; the I term finds
    # the power the floor / load / stiff wheel actually need.
    kp, ki = 0.002, 0.004
    power_guess = rate_target / 500.0

    # Wait for live status from the chair.
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and (read_odom(dongle) is None or dongle.status["chair"] != "1"):
        time.sleep(0.05)
    if dongle.status["chair"] != "1" or read_odom(dongle) is None:
        print("Chair not connected (no odometry). Is the dongle paired and the chair on?")
        return
    if dongle.status["enc"] != "1":
        print("Encoders not healthy (enc=0); not turning.")
        return

    start = read_odom(dongle)[0]
    print(f"Turning {'counter-clockwise' if args.ccw else 'clockwise'} {args.turns:g} turn(s) at "
          f"{rate_target:g} deg/s (about {target / rate_target:.0f} s), power limit {limit:.2f}. "
          "Space/Ctrl+C: stop.")
    timeout = time.monotonic() + 15 + 2 * target / rate_target
    stopped_by = "target"
    integral = power_guess
    power = 0.0
    saturated = False
    last = time.monotonic()
    rates = []
    try:
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            heading, rate = read_odom(dongle)
            turned = (heading - start) * sign
            measured = rate * sign
            error = rate_target - measured
            integral = min(max(integral + ki * error * dt, 0.0), limit)
            power = min(max(integral + kp * error, 0.0), limit)
            saturated = power >= limit
            dongle.drive(0, sign * power)  # D only when it changes; H keeps the heartbeat
            dongle.send("H")
            if turned > 0.25 * target:
                rates.append(measured)
            print(f"\r  turned {turned:7.1f} / {target:.0f} deg   rate {measured:6.1f} deg/s   "
                  f"power {power:.2f}{' (LIMIT)' if saturated else ''}   ", end="", flush=True)
            if turned + abs(measured) * lead_s >= target:
                break
            if time.monotonic() > timeout or dongle.status["enc"] != "1":
                stopped_by = "timeout or encoder fault"
                break
            if read_key() in (" ", "q"):
                stopped_by = "you"
                break
            time.sleep(SEND_INTERVAL_S)
    except KeyboardInterrupt:
        stopped_by = "you"
    finally:
        dongle.drive(0, 0)

    # Keep the heartbeat going while it coasts to a stop, then report.
    still_since = None
    end = time.monotonic() + 3
    while time.monotonic() < end:
        dongle.send("H")
        rate = read_odom(dongle)[1]
        if abs(rate) < 1:
            still_since = still_since or time.monotonic()
            if time.monotonic() - still_since > 0.5:
                break
        else:
            still_since = None
        time.sleep(SEND_INTERVAL_S)
    final = (read_odom(dongle)[0] - start) * sign
    avg = f"{sum(rates) / len(rates):.1f}" if rates else "?"
    print(f"\nStopped by {stopped_by}. Chair measured {final:.1f} deg ({final - target:+.1f} vs {target:.0f}); "
          f"average rate {avg} deg/s (asked {rate_target:g}), final power {power:.2f}.")
    if saturated:
        print(f"Power hit the limit; for this rate use a higher --max (now {limit:.2f}).")
    print("Now compare with the real chair: if it lines up with the measured number, the odometry is right.")


def read_motion(dongle):
    """(heading deg, v m/s, speed left, speed right m/s, dist left, dist right m) from the status
    lines, or None."""
    with dongle.lock:
        odom, vel, wheels, dist = (dongle.status[k] for k in ("odom", "vel", "wheels", "dist"))
    try:
        h = float(odom.split()[2])
        vl, vr = (float(v) for v in wheels.split()[:2])
        dl, dr = (float(v) for v in dist.split()[:2])
        return h, float(vel.split()[0]), vl, vr, dl, dr
    except (IndexError, ValueError):
        return None


def cmd_straight(dongle, args):
    """Test: drive straight at --speed m/s until the chair's odometry says --distance metres,
    then stop and report what the chair measured. Compare with a tape measure.

    Runs on the laptop like `turn`, through the normal D/H stream: each wheel has its own PI
    loop on its measured speed (the right motor is weaker), and a heading correction slows one
    wheel / speeds up the other to keep the starting heading. A preview of phase 2, which does
    this on the chair at 100 Hz."""
    target = abs(args.distance)
    sign = -1 if args.back else 1
    speed_target = abs(args.speed)
    limit = args.max
    lead_s = 0.12
    kp, ki = 0.4, 0.8        # wheel loops: power per m/s
    k_heading = 0.01         # m/s speed difference per degree of heading error
    max_heading_dv = 0.1     # m/s

    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and (read_motion(dongle) is None or dongle.status["chair"] != "1"):
        time.sleep(0.05)
    if dongle.status["chair"] != "1" or read_motion(dongle) is None:
        print("Chair not connected (no odometry). Is the dongle paired and the chair on?")
        return
    if dongle.status["enc"] != "1":
        print("Encoders not healthy (enc=0); not driving.")
        return

    h0, _, _, _, dl0, dr0 = read_motion(dongle)
    print(f"Driving {'backwards' if args.back else 'forwards'} {target:g} m at {speed_target:g} m/s "
          f"(about {target / speed_target:.0f} s), power limit {limit:.2f}. Space/Ctrl+C: stop.")
    timeout = time.monotonic() + 15 + 2 * target / speed_target
    stopped_by = "target"
    # Everything below is in the driving direction (positive = the way we're going).
    integral = [speed_target / 3.0, speed_target / 3.0]  # left, right
    power = [0.0, 0.0]
    saturated = False
    last = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            h, v, vl, vr, dl, dr = read_motion(dongle)
            driven = ((dl - dl0) + (dr - dr0)) / 2 * sign
            heading_err = (h - h0) * sign  # > 0: turned towards the faster-left side
            dv = max(-max_heading_dv, min(max_heading_dv, k_heading * heading_err))
            targets = [speed_target - dv, speed_target + dv]
            measured = [vl * sign, vr * sign]
            saturated = False
            for i in range(2):
                error = targets[i] - measured[i]
                integral[i] = min(max(integral[i] + ki * error * dt, 0.0), limit)
                power[i] = min(max(integral[i] + kp * error, 0.0), limit)
                saturated |= power[i] >= limit
            # D is joystick order; drive(throttle, steering): left = t + s, right = t - s
            dongle.drive(sign * (power[0] + power[1]) / 2, sign * (power[0] - power[1]) / 2)
            dongle.send("H")
            print(f"\r  driven {driven:6.3f} / {target:g} m   speed {v * sign:5.2f} m/s   "
                  f"heading {h - h0:+5.1f}   power L {power[0]:.2f} R {power[1]:.2f}"
                  f"{' (LIMIT)' if saturated else ''}   ", end="", flush=True)
            if driven + abs(v) * lead_s >= target:
                break
            if time.monotonic() > timeout or dongle.status["enc"] != "1":
                stopped_by = "timeout or encoder fault"
                break
            if read_key() in (" ", "q"):
                stopped_by = "you"
                break
            time.sleep(SEND_INTERVAL_S)
    except KeyboardInterrupt:
        stopped_by = "you"
    finally:
        dongle.drive(0, 0)

    still_since = None
    end = time.monotonic() + 3
    while time.monotonic() < end:
        dongle.send("H")
        if abs(read_motion(dongle)[1]) < 0.005:
            still_since = still_since or time.monotonic()
            if time.monotonic() - still_since > 0.5:
                break
        else:
            still_since = None
        time.sleep(SEND_INTERVAL_S)
    h, _, _, _, dl, dr = read_motion(dongle)
    left, right = (dl - dl0) * sign, (dr - dr0) * sign
    print(f"\nStopped by {stopped_by}. Chair measured {(left + right) / 2:.3f} m "
          f"(left wheel {left:.3f}, right {right:.3f}); heading changed {h - h0:+.1f} deg.")
    if saturated:
        print(f"Power hit the limit; for this speed use a higher --max (now {limit:.2f}).")
    print("Measure the real distance (same point on the chair, start to end) and compare.")


def cmd_vsteps(dongle, args):
    """Automatic velocity (V) steps for tuning the wheel loops. Wheels off the ground first,
    then on the floor. Best with --log, then: python tools/encoder_eval.py <csv>"""
    track = float(dongle.config.get("track", "0.54").split()[0]) if dongle.config else 0.54
    one_wheel = math.degrees(2 * 0.2 / track)  # turn rate at which the right wheel's target is 0
    # (m/s, deg/s, seconds)
    sequence = [
        (0, 0, 2), (0.2, 0, 4), (0.5, 0, 6), (0.2, 0, 3), (0, 0, 3),
        (-0.3, 0, 4), (0, 0, 3), (0, 60, 4), (0, -60, 4), (0, 0, 3),
        (0.2, one_wheel, 4), (0, 0, 3),
    ]
    total = sum(step[2] for step in sequence)
    ramp_text = "no ramp (steps)" if args.accel <= 0 else f"ramped at {args.accel:g} m/s^2 / {args.accel_w:g} deg/s^2"
    print(f"Velocity steps up to 0.5 m/s / 60 deg/s, {ramp_text}, {total} s. Wheels off the ground or a "
          "clear floor! Space/Ctrl+C stops.")
    dongle.on_message = quiet_printer()
    ramp = VRamp(dongle, args.accel, args.accel_w)
    try:
        for v, w, seconds in sequence:
            ramp.set(v, w)
            if args.log_writer:
                args.log_writer.note(f"V {v:.3f} {w:.1f}")
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                ramp.update()
                dongle.send("H")
                print(f"\rV {ramp.v:+.2f} m/s {ramp.w:+5.1f} deg/s   {dongle.status_text()}   ", end="", flush=True)
                if read_key() in (" ", "q"):
                    raise KeyboardInterrupt
                time.sleep(SEND_INTERVAL_S)
    except KeyboardInterrupt:
        pass
    finally:
        dongle.drive(0, 0)
        print()


def cmd_line(dongle, args):
    """Sends one line (e.g. "SET wheel_d 0.29") and shows the replies for a moment."""
    line = " ".join(args.words)
    if not line:
        print('Give the line to send, e.g.:  cmd SET filter pll')
        return
    dongle.send(line)
    time.sleep(1.5)


def cmd_simple(command):
    def run(dongle, args):
        dongle.send(command)
        time.sleep(args.seconds if command == "PAIR" else 0.5)

    return run


def cmd_monitor(dongle, args):
    print("Showing dongle output. Ctrl+C stops.")
    try:
        while True:
            print(f"\r{dongle.status_text()}   ", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()


COMMANDS = {
    "monitor": cmd_monitor,
    "drive": cmd_drive,
    "sweep": cmd_sweep,
    "dropout": cmd_dropout,
    "pair": cmd_simple("PAIR"),
    "forget": cmd_simple("FORGET"),
    "setup": cmd_simple("SETUP"),
    "info": cmd_simple("INFO"),
    "steps": cmd_steps,
    "vsteps": cmd_vsteps,
    "cmd": cmd_line,
    "turn": cmd_turn,
    "straight": cmd_straight,
}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", help="dongle serial port, e.g. COM7 or /dev/ttyACM0, or \"auto\" to find it")
    parser.add_argument("command", choices=COMMANDS.keys())
    parser.add_argument("--max", type=float, default=0.3,
                        help="speed scale 0..1 (default 0.3); for turn: the power limit")
    parser.add_argument("--seconds", type=float, default=20, help="duration for sweep / pair (default 20)")
    parser.add_argument("--log", metavar="CSV", help="record 200 Hz encoder telemetry to this file")
    parser.add_argument("--rate", type=float, default=36, help="turn: turn rate in deg/s (default 36 = 10 s per turn)")
    parser.add_argument("--turns", type=float, default=1, help="turn: number of full turns (default 1)")
    parser.add_argument("--ccw", action="store_true", help="turn: counter-clockwise instead of clockwise")
    parser.add_argument("--distance", type=float, default=3, help="straight: distance in m (default 3)")
    parser.add_argument("--speed", type=float, default=0.3, help="straight: speed in m/s (default 0.3)")
    parser.add_argument("--back", action="store_true", help="straight: drive backwards")
    parser.add_argument("--accel", type=float, default=0.5,
                        help="drive --velocity / vsteps: ramp speed changes at this m/s^2 (default 0.5; 0 = no ramp)")
    parser.add_argument("--accel-w", type=float, default=90,
                        help="drive --velocity / vsteps: ramp turn-rate changes at this deg/s^2 (default 90)")
    parser.add_argument("--fine", action="store_true",
                        help=f"drive --velocity: {FINE_FACTOR}x smaller arrow steps "
                             f"({V_STEP / FINE_FACTOR:g} m/s, {W_STEP / FINE_FACTOR:g} deg/s)")
    parser.add_argument("--v-step", type=float, help=f"drive --velocity: m/s per arrow press (default {V_STEP:g})")
    parser.add_argument("--w-step", type=float, help=f"drive --velocity: deg/s per arrow press (default {W_STEP:g})")
    parser.add_argument("--velocity", action="store_true",
                        help="drive: use V (speed control: m/s, deg/s) instead of D (motor power)")
    parser.add_argument("words", nargs="*", help="for 'cmd': the line to send")
    args = parser.parse_args()
    args.max = max(0.0, min(1.0, args.max))

    dongle = Dongle(args.port)
    args.log_writer = None
    try:
        time.sleep(0.3)  # let the first status lines arrive
        if args.log:
            args.log_writer = TelemetryLog(dongle, args.log)
        COMMANDS[args.command](dongle, args)
    finally:
        if args.log_writer:
            args.log_writer.close()
        dongle.close()


if __name__ == "__main__":
    main()
