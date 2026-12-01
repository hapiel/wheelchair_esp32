#!/usr/bin/env python3
"""Voice control for the wheelchair: offline speech recognition (Vosk) -> fixed command patterns
-> velocity-mode moves (V / STOP), checked against the chair's odometry. Free, no internet.

    pip install pyserial vosk sounddevice

    python tools/voice.py auto                 # speak; "auto" finds the dongle (or COM7 etc.)
    python tools/voice.py auto --type          # type the phrases instead of speaking
    python tools/voice.py sim --type           # no chair at all: simulated chair, typed phrases
    python tools/voice.py sim                  # simulated chair, microphone
    python tools/voice.py --list-mics          # show microphones (use --mic <number>)

The first run downloads the small English Vosk model (~40 MB) to ~/.cache/vosk; after that it
works offline. Or pass --model <folder> for a model you downloaded from alphacephei.com/vosk/models.

Phrases (English; extra words like "please" are ignored):
    stop                                    immediate STOP (acts while you are still speaking)
    go forward / go back / drive forward fast / go forward slowly / as fast as you can
    go forward 30 centimeters / back one and a half meters / forward a meter
    faster / slower                         changes the speed of what is running
    turn 20 degrees / turn left / turn right 45 degrees / turn a quarter / turn around
    keep turning left                       spin on the spot until "stop"
    circle of 3 meters diameter / circle left with a radius of 2 meters / drive in a circle
    bigger circle / smaller circle
    square of 1 meter / square to the left
    stop and go / stop and go at 2 hertz    speed pulses smoothly between 0 and the cruise speed

Turning without "left" goes right (clockwise). Continuous moves (go forward, circles, stop and go,
keep turning) run until the next command. Distances and angles end on the chair's odometry.

Safety: this script sends the H heartbeat while it runs, so the chair drives only while it is
alive; Ctrl+C or closing it stops the chair. Speeds are capped by --max-speed / --max-turn. The
operator and the hardware kill switch stay in charge: the microphone can mishear, and sound from
the PA or the audience can trigger a command. Use a close-talking headset mic. Test with the
wheels off the ground first.
"""

import argparse
import json
import math
import os
import queue
import re
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

TICK_S = 0.02            # 50 Hz: H heartbeat and control loop
V_SEND_INTERVAL_S = 0.05  # a changing V line at most every 50 ms (they are relayed to the chair)
ODOM_LATENCY_S = 0.1     # odometry is 20 Hz plus radio: stop this much early (at the current speed)
LINE_TOL_M = 0.01
SPIN_TOL_DEG = 1.0
CRAWL_V = 0.05           # m/s, slowest speed at the end of a distance move
CRAWL_W = 8.0            # deg/s, slowest turn rate at the end of a turn
DEFAULT_CIRCLE_DIAMETER = 3.0
CIRCLE_SCALE = 1.5       # "bigger circle" / "smaller circle"
SPEED_SCALE = 1.5        # "faster" / "slower"


# --------------------------------------------------------------------------------------------
# Parsing: text -> intent tuple. Pure functions, tested in tools/test_voice.py.

SMALL = {
    "zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7,
    "eight": 8, "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14,
    "fifteen": 15, "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19,
}
TENS = {
    "twenty": 20, "thirty": 30, "forty": 40, "fifty": 50, "sixty": 60, "seventy": 70,
    "eighty": 80, "ninety": 90,
}
UNIT_WORDS = {
    "cm": "cm", "centimeter": "cm", "centimeters": "cm", "centimetre": "cm", "centimetres": "cm",
    "m": "m", "meter": "m", "meters": "m", "metre": "m", "metres": "m",
    "deg": "deg", "degree": "deg", "degrees": "deg", "°": "deg",
    "hz": "hz", "hertz": "hz",
}
OTHER_WORDS = """
stop and go forward forwards ahead back backward backwards reverse drive move turn spin rotate
left right clockwise counterclockwise anticlockwise quarter quarters half full around way all the
circle circles diameter radius of in a an bigger larger wider smaller tighter square fast faster
slow slower slowly as you can possible speed max maximum continuously keep going turning times
per second at frequency point hundred with to by please now it
""".split()


def _is_num_word(tok):
    return tok in SMALL or tok in TENS or tok == "hundred"


def numbers_to_digits(tokens):
    """['thirty', 'five', 'cm'] -> ['35', 'cm'];  ['one', 'and', 'a', 'half'] -> ['1.5'];
    ['one', 'point', 'five'] -> ['1.5']."""
    out, i, n = [], 0, len(tokens)
    while i < n:
        tok = tokens[i]
        if not (_is_num_word(tok) or re.fullmatch(r"\d+(\.\d+)?", tok)):
            out.append(tok)
            i += 1
            continue
        if re.fullmatch(r"\d+(\.\d+)?", tok):
            value = float(tok)
            i += 1
        else:
            value = 0
            while i < n:
                t = tokens[i]
                if t in SMALL:
                    value += SMALL[t]
                elif t in TENS:
                    value += TENS[t]
                elif t == "hundred":
                    value = (value or 1) * 100
                elif t == "and" and i + 1 < n and _is_num_word(tokens[i + 1]):
                    pass  # "one hundred and twenty"
                else:
                    break
                i += 1
            if i + 1 < n and tokens[i] == "point" and tokens[i + 1] in SMALL:
                i += 1
                decimals = ""
                while i < n and tokens[i] in SMALL and SMALL[tokens[i]] < 10:
                    decimals += str(SMALL[tokens[i]])
                    i += 1
                value = float(f"{int(value)}.{decimals}")
        if tokens[i:i + 3] == ["and", "a", "half"]:
            value += 0.5
            i += 3
        out.append(f"{value:g}")
    return out


def normalize(text):
    text = text.lower().replace("-", " ")
    text = re.sub(r"(\d)([a-z°])", r"\1 \2", text)  # "30cm" -> "30 cm"
    tokens = re.findall(r"[a-z]+|\d+(?:\.\d+)?|°", text)
    tokens = [UNIT_WORDS.get(t, t) for t in tokens]
    return " ".join(numbers_to_digits(tokens))


NUM = r"(\d+(?:\.\d+)?)"


def find_distance(s):
    """Metres, or None."""
    m = re.search(rf"{NUM} (cm|m)\b", s)
    if m:
        return float(m.group(1)) / (100 if m.group(2) == "cm" else 1)
    if re.search(r"\bhalf an? m\b", s):
        return 0.5
    if re.search(r"\ban? m\b", s):
        return 1.0
    return None


def find_direction(s):
    """+1 = right / clockwise, -1 = left / counter-clockwise, None if not said."""
    if re.search(r"\b(counterclockwise|anticlockwise|counter clockwise|anti clockwise)\b", s):
        return -1
    if re.search(r"\b(left)\b", s):
        return -1
    if re.search(r"\b(right|clockwise)\b", s):
        return 1
    return None


def find_speed_word(s):
    if re.search(r"\b(as fast as (you can|possible)|full speed|max(imum)? speed|fast)\b", s):
        return "fast"
    if re.search(r"\b(slow|slowly)\b", s):
        return "slow"
    return None


def parse(text):
    """Returns an intent tuple, or None if the phrase is not understood.

        ("stop",)
        ("drive", direction +1/-1, speed_word)           continuous
        ("line", metres (negative = back), speed_word)
        ("spin", degrees (positive = clockwise))
        ("spin_cont", direction)                          continuous
        ("circle", diameter m or None, direction or None) continuous
        ("circle_scale", factor)
        ("square", side m, direction)
        ("pulse", hertz)
        ("speed_scale", factor)
    """
    s = normalize(text)
    if not s:
        return None

    if re.search(r"\bstop and go\b", s):
        m = re.search(rf"{NUM} (hz|times (a|per) second)", s)
        return ("pulse", float(m.group(1)) if m else 1.0)
    if re.search(r"\bstop\b", s):
        return ("stop",)

    if re.search(r"\b(bigger|larger|wider)\b", s):
        return ("circle_scale", CIRCLE_SCALE)
    if re.search(r"\b(smaller|tighter)\b", s):
        return ("circle_scale", 1 / CIRCLE_SCALE)

    if re.search(r"\bsquare\b", s):
        return ("square", find_distance(s) or 1.0, find_direction(s) or 1)

    # "turn a full circle" is a turn on the spot; any other "circle" is driving in a circle.
    full_turn = re.search(r"\b(full (turn|circle)|all the way around|360 deg)\b", s)
    if re.search(r"\bcircles?\b", s) and not full_turn:
        size = find_distance(s)
        diameter = None if size is None else (size * 2 if re.search(r"\bradius\b", s) else size)
        return ("circle", diameter, find_direction(s))

    if re.search(r"\b(faster|speed up)\b", s):
        return ("speed_scale", SPEED_SCALE)
    if re.search(r"\b(slower|slow down)\b", s):
        return ("speed_scale", 1 / SPEED_SCALE)

    if re.search(r"\b(turn|turning|spin|rotate)\b", s):
        direction = find_direction(s) or 1
        if re.search(r"\b(keep (turning|spinning)|spin)\b", s) and not re.search(rf"{NUM} deg|quarter|half|around", s):
            return ("spin_cont", direction)
        m = re.search(rf"{NUM} deg", s)
        if m:
            degrees = float(m.group(1))
        elif full_turn:
            degrees = 360
        elif re.search(r"\b3 quarters?\b", s):
            degrees = 270
        elif re.search(r"\bquarter\b", s):
            degrees = 90
        elif re.search(r"\b(half|around)\b", s):
            degrees = 180
        elif find_direction(s) is not None:
            degrees = 90  # "turn left"
        else:
            return None
        return ("spin", direction * degrees)

    back = re.search(r"\b(back|backward|backwards|reverse)\b", s)
    forward = re.search(r"\b(forward|forwards|ahead|go|drive|move)\b", s)
    speed = find_speed_word(s)
    if back or forward or speed == "fast":
        sign = -1 if back else 1
        distance = find_distance(s)
        if distance is not None:
            return ("line", sign * distance, speed)
        return ("drive", sign, speed)
    return None


def vocabulary():
    """Words for the recognizer's fixed grammar."""
    words = set(SMALL) | set(TENS) | set(OTHER_WORDS)
    words |= {w for w in UNIT_WORDS if w.isalpha() and len(w) > 2}
    return sorted(words)


# --------------------------------------------------------------------------------------------
# Moves. Each has tick(motion, now) -> (v m/s, w deg/s) or None when finished.
# motion: Motion snapshot from the chair's odometry, or None if there is none.

class Motion:
    def __init__(self, heading, v, dist):
        self.heading, self.v, self.dist = heading, v, dist


class Cruise:
    needs_odom = False

    def __init__(self, v, w, label):
        self.v, self.w, self.label = v, w, label

    def tick(self, m, now):
        return self.v, self.w


class Pulse:
    """Stop and go: speed follows 0.5 - 0.5 cos, so it starts and stops smoothly."""
    needs_odom = False

    def __init__(self, hz, peak, accel):
        # The peak acceleration of the wave is peak * pi * hz; keep it within --accel, otherwise
        # the ramp limit would flatten the wave.
        peak = min(peak, accel / (math.pi * hz))
        self.hz, self.peak, self.t0 = hz, peak, None
        self.label = f"stop and go at {hz:g} Hz, peak {peak:.2f} m/s"

    def tick(self, m, now):
        if self.t0 is None:
            self.t0 = now
        return self.peak * (0.5 - 0.5 * math.cos(2 * math.pi * self.hz * (now - self.t0))), 0.0


class Pause:
    needs_odom = False

    def __init__(self, seconds):
        self.seconds, self.t0, self.label = seconds, None, "pause"

    def tick(self, m, now):
        if self.t0 is None:
            self.t0 = now
        return None if now - self.t0 >= self.seconds else (0.0, 0.0)


class Line:
    """Straight for a distance, decelerating so it ends close to the target."""
    needs_odom = True

    def __init__(self, metres, speed, decel):
        self.target, self.sign = abs(metres), (1 if metres >= 0 else -1)
        self.speed, self.decel = speed, decel
        self.start = self.t0 = None
        self.timeout = self.target / speed * 2 + 5
        self.label = f"{'forward' if metres >= 0 else 'back'} {self.target:.2f} m at {speed:.2f} m/s"

    def tick(self, m, now):
        if self.start is None:
            self.start, self.t0 = m.dist, now
        if now - self.t0 > self.timeout:
            raise MoveError("distance not reached in time (odometry stuck or chair blocked?)")
        travelled = self.sign * (m.dist - self.start)
        remaining = self.target - travelled - abs(m.v) * ODOM_LATENCY_S
        if remaining <= LINE_TOL_M:
            return None
        v = min(self.speed, max(CRAWL_V, math.sqrt(2 * self.decel * remaining)))
        return self.sign * v, 0.0


class Spin:
    """Turn on the spot by an angle (clockwise positive), decelerating at the end."""
    needs_odom = True

    def __init__(self, degrees, rate, decel):
        self.target, self.sign = abs(degrees), (1 if degrees >= 0 else -1)
        self.rate, self.decel = rate, decel
        self.start = self.t0 = self.last_heading = None
        self.w_cmd = 0.0
        self.timeout = self.target / rate * 2 + 5
        self.label = f"turn {degrees:+.0f} deg at {rate:.0f} deg/s"

    def tick(self, m, now):
        if self.start is None:
            self.start, self.t0 = m.heading, now
        if now - self.t0 > self.timeout:
            raise MoveError("angle not reached in time (odometry stuck or chair blocked?)")
        turned = self.sign * (m.heading - self.start)
        remaining = self.target - turned - abs(self.w_cmd) * ODOM_LATENCY_S
        if remaining <= SPIN_TOL_DEG:
            return None
        self.w_cmd = self.sign * min(self.rate, max(CRAWL_W, math.sqrt(2 * self.decel * remaining)))
        return 0.0, self.w_cmd


class Sequence:
    def __init__(self, steps, label):
        self.steps, self.label, self.i = steps, label, 0
        self.needs_odom = any(s.needs_odom for s in steps)

    def tick(self, m, now):
        while self.i < len(self.steps):
            step = self.steps[self.i]
            if step.needs_odom and m is None:
                raise MoveError("no odometry from the chair")
            out = step.tick(m, now)
            if out is not None:
                return out
            self.i += 1
        return None


class MoveError(Exception):
    pass


# --------------------------------------------------------------------------------------------
# Executor: 50 Hz loop that sends H, runs the current move and sends V / STOP.

def read_motion(dongle):
    with dongle.lock:
        odom, vel, dist = dongle.status["odom"], dongle.status["vel"], dongle.status["dist"]
    try:
        dl, dr = (float(x) for x in dist.split()[:2])
        return Motion(float(odom.split()[2]), float(vel.split()[0]), (dl + dr) / 2)
    except (IndexError, ValueError):
        return None


class Executor:
    def __init__(self, dongle, args):
        self.dongle, self.args = dongle, args
        self.lock = threading.Lock()
        self.move = None
        self.v = self.w = 0.0            # shaped command
        self.last_sent, self.last_send_time = None, 0.0
        self.cruise = args.speed
        self.circle_diameter = DEFAULT_CIRCLE_DIAMETER
        self.circle_dir = 1
        self.running = True
        self.last_tick = time.monotonic()
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        with self.lock:
            self._send("STOP")  # velocity mode, standing still
        self.thread.start()

    # -- commands (called from the recognizer thread)

    def stop(self, reason="stop"):
        with self.lock:
            was_moving = self.move is not None or self.v or self.w
            self.move = None
            self.v = self.w = 0.0
            self._send("STOP")
            self.last_sent = "V 0.000 0.0"
        if was_moving:
            log(f"STOP ({reason})")

    def apply(self, intent):
        kind = intent[0]
        a = self.args
        if kind == "stop":
            self.stop("voice")
            return
        if kind == "speed_scale":
            self.cruise = clamp(self.cruise * intent[1], 0.05, a.max_speed)
            log(f"cruise speed now {self.cruise:.2f} m/s")
            with self.lock:
                current = self.move
            if isinstance(current, Cruise) and current.v:
                self._set(self._cruise_move(current.v > 0, current.w != 0))
            elif isinstance(current, Pulse):
                self._set(Pulse(current.hz, self.cruise, a.accel))
            return
        if kind == "drive":
            _, sign, speed_word = intent
            v = self._speed(speed_word)
            if speed_word is None:
                v = self.cruise
            self._set(Cruise(sign * v, 0.0, f"{'forward' if sign > 0 else 'back'} at {v:.2f} m/s"))
        elif kind == "line":
            _, metres, speed_word = intent
            self._set(Line(metres, self._speed(speed_word), a.accel * 0.8))
        elif kind == "spin":
            self._set(Spin(intent[1], a.turn_rate, a.accel_w * 0.8))
        elif kind == "spin_cont":
            self._set(Cruise(0.0, intent[1] * a.turn_rate, f"turning {'right' if intent[1] > 0 else 'left'}"))
        elif kind == "circle":
            _, diameter, direction = intent
            if diameter is not None:
                self.circle_diameter = diameter
            if direction is not None:
                self.circle_dir = direction
            self._set(self._cruise_move(True, True))
        elif kind == "circle_scale":
            self.circle_diameter *= intent[1]
            self._set(self._cruise_move(True, True))
        elif kind == "square":
            _, side, direction = intent
            steps = []
            for _ in range(4):
                steps += [Line(side, self.cruise, a.accel * 0.8), Pause(0.3),
                          Spin(direction * 90, a.turn_rate, a.accel_w * 0.8), Pause(0.3)]
            self._set(Sequence(steps, f"square of {side:g} m to the {'right' if direction > 0 else 'left'}"))
        elif kind == "pulse":
            self._set(Pulse(clamp(intent[1], 0.1, 3.0), self.cruise, a.accel))

    def _speed(self, word):
        if word == "fast":
            return self.args.max_speed
        if word == "slow":
            return min(self.args.slow, self.cruise)
        return self.cruise

    def _cruise_move(self, forward, circle):
        if not circle:
            v = self.cruise if forward else -self.cruise
            return Cruise(v, 0.0, f"{'forward' if forward else 'back'} at {self.cruise:.2f} m/s")
        r = self.circle_diameter / 2
        v = self.cruise
        w = math.degrees(v / r)
        if w > self.args.max_turn:      # tight circle: slow down instead of exceeding the turn rate
            w = self.args.max_turn
            v = math.radians(w) * r
        side = "right" if self.circle_dir > 0 else "left"
        return Cruise(v, self.circle_dir * w, f"circle {self.circle_diameter:.2f} m diameter to the {side}, {v:.2f} m/s")

    def _set(self, move):
        with self.lock:
            self.move = move
        log(f"-> {move.label}")

    # -- loop

    def _send(self, line):
        self.dongle.send(line)

    def _loop(self):
        next_tick = time.monotonic()
        while self.running:
            now = time.monotonic()
            try:
                self._tick(now)
            except Exception as e:  # never leave the chair driving on a bug
                self.stop(f"error: {e}")
            next_tick += TICK_S
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def _tick(self, now):
        a = self.args
        dt, self.last_tick = now - self.last_tick, now
        with self.lock:
            self._send("H")
            move = self.move
            if move is None:
                return
            if self.dongle.status.get("chair") != "1":
                self.move, self.v, self.w = None, 0.0, 0.0
                self._send("STOP")
                log("STOP (chair not connected)")
                return
            m = read_motion(self.dongle)
            try:
                if move.needs_odom and m is None:
                    raise MoveError("no odometry from the chair")
                target = move.tick(m, now)
            except MoveError as e:
                target = None
                log(f"STOP ({e})")
            if target is None:
                self.move, self.v, self.w = None, 0.0, 0.0
                self._send("STOP")
                self.last_sent = "V 0.000 0.0"
                if not isinstance(move, Cruise):
                    log(f"done: {move.label}")
                return
            tv = clamp(target[0], -a.max_speed, a.max_speed)
            tw = clamp(target[1], -a.max_turn, a.max_turn)
            self.v = approach(self.v, tv, a.accel * dt)
            self.w = approach(self.w, tw, a.accel_w * dt)
            line = f"V {self.v:.3f} {self.w:.1f}"
            settled = self.v == tv and self.w == tw
            if line != self.last_sent and (settled or now - self.last_send_time >= V_SEND_INTERVAL_S):
                self._send(line)
                self.last_sent, self.last_send_time = line, now

    def shutdown(self):
        self.stop("exit")
        self.running = False
        self.thread.join(timeout=1)
        with self.lock:
            self._send("STOP")


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def approach(x, target, step):
    if abs(target - x) <= step:
        return target
    return x + step if target > x else x - step


def log(text):
    print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)


# --------------------------------------------------------------------------------------------
# Simulated chair (python tools/voice.py sim): integrates V lines into odometry status lines.

class SimDongle:
    TRACK = 0.55

    def __init__(self, quiet=False):
        self.lock = threading.Lock()
        self.status = {"chair": "1", "odom": "0 0 0", "vel": "0 0", "dist": "0 0", "wheels": "0 0"}
        self.on_message = print
        self.quiet = quiet
        self.target = (0.0, 0.0)
        self.v = self.w = 0.0
        self.x = self.y = self.h = self.dl = self.dr = 0.0
        self.last_h = time.monotonic()
        self.running = True
        self.sent = []  # every line, for tests
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, line):
        self.sent.append(line)
        parts = line.split()
        if parts[0] == "H":
            self.last_h = time.monotonic()
        elif parts[0] == "STOP":
            self.target = (0.0, 0.0)
        elif parts[0] == "V":
            self.target = (float(parts[1]), float(parts[2]))
            if not self.quiet:
                print(f"    sim: {line}")

    def _run(self):
        dt, n = 0.01, 0
        while self.running:
            time.sleep(dt)
            tv, tw = self.target
            if time.monotonic() - self.last_h > 0.2:
                tv, tw = 0.0, 0.0  # dongle heartbeat timeout
            k = dt / 0.1           # motors lag ~0.1 s
            self.v += (tv - self.v) * k
            self.w += (tw - self.w) * k
            wr = math.radians(self.w)
            self.h += self.w * dt
            self.x += self.v * math.cos(math.radians(self.h)) * dt
            self.y += self.v * math.sin(math.radians(self.h)) * dt
            self.dl += (self.v + wr * self.TRACK / 2) * dt
            self.dr += (self.v - wr * self.TRACK / 2) * dt
            n += 1
            if n % 5 == 0:  # status lines at 20 Hz, like the dongle
                with self.lock:
                    self.status.update(odom=f"{self.x:.3f} {self.y:.3f} {self.h:.1f}",
                                       vel=f"{self.v:.3f} {self.w:.1f}", dist=f"{self.dl:.3f} {self.dr:.3f}")

    def close(self):
        self.running = False


# --------------------------------------------------------------------------------------------
# Input: microphone (Vosk) or typed lines.

def handle_text(executor, text, source):
    intent = parse(text)
    if intent is None:
        log(f"? \"{text}\" (not understood)")
        if executor.args.beep:
            executor.dongle.send("B 60")
        return
    log(f"{source}: \"{text}\" -> {intent}")
    executor.apply(intent)


def run_typed(executor):
    print("Type a phrase and press Enter (empty line = stop, Ctrl+C = quit).")
    while True:
        try:
            line = input()
        except EOFError:
            return
        if not line.strip():
            executor.stop("empty line")
            continue
        handle_text(executor, line, "typed")


def run_voice(executor, args):
    try:
        import sounddevice as sd
        import vosk
    except ImportError:
        sys.exit("Needs vosk and sounddevice:  pip install vosk sounddevice")

    vosk.SetLogLevel(-1)
    model = vosk.Model(args.model) if args.model else vosk.Model(lang="en-us")
    rate = 16000
    grammar = json.dumps(vocabulary() + ["[unk]"])
    rec = vosk.KaldiRecognizer(model, rate, grammar) if not args.free else vosk.KaldiRecognizer(model, rate)
    rec.SetWords(True)

    audio = queue.Queue()

    def callback(indata, frames, t, status):
        audio.put(bytes(indata))

    stopped_in_utterance = False
    with sd.RawInputStream(samplerate=rate, blocksize=800, device=args.mic, dtype="int16",
                           channels=1, callback=callback):
        log("Listening. Say \"stop\" to stop; Ctrl+C to quit.")
        while True:
            data = audio.get()
            if rec.AcceptWaveform(data):
                result = json.loads(rec.Result())
                text = result.get("text", "").replace("[unk]", "").strip()
                words = result.get("result", [])
                conf = min((w.get("conf", 1.0) for w in words), default=0.0)
                if text:
                    if "stop" in text.split() and not re.search(r"\bstop and go\b", text):
                        if not stopped_in_utterance:
                            executor.stop("voice")
                    elif conf < args.min_conf:
                        log(f"? \"{text}\" (unsure, confidence {conf:.2f}; ignored)")
                    else:
                        handle_text(executor, text, f"heard ({conf:.2f})")
                stopped_in_utterance = False
            else:
                partial = json.loads(rec.PartialResult()).get("partial", "")
                # "stop" acts before the sentence is finished. (In "stop and go" it stops first,
                # then the pulsing starts when the sentence ends.)
                if not stopped_in_utterance and "stop" in partial.split():
                    stopped_in_utterance = True
                    executor.stop("voice")


def list_mics():
    import sounddevice as sd
    for i, d in enumerate(sd.query_devices()):
        if d["max_input_channels"] > 0:
            print(f"  {i:3d}  {d['name']}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port", nargs="?", help="dongle serial port (COM7), \"auto\", or \"sim\" for a simulated chair")
    p.add_argument("--type", action="store_true", help="type phrases instead of speaking")
    p.add_argument("--mic", type=int, default=None, help="microphone number (see --list-mics)")
    p.add_argument("--list-mics", action="store_true")
    p.add_argument("--model", help="Vosk model folder (default: download the small English model)")
    p.add_argument("--free", action="store_true",
                   help="recognize any words instead of only the command vocabulary (slower to match, more mistakes)")
    p.add_argument("--min-conf", type=float, default=0.6, help="ignore phrases with a word below this confidence")
    p.add_argument("--speed", type=float, default=0.3, help="cruise speed m/s (default 0.3)")
    p.add_argument("--slow", type=float, default=0.15, help="speed for \"slowly\" (default 0.15)")
    p.add_argument("--max-speed", type=float, default=0.6, help="\"as fast as you can\" and cap, m/s (default 0.6)")
    p.add_argument("--turn-rate", type=float, default=45, help="turn on the spot, deg/s (default 45)")
    p.add_argument("--max-turn", type=float, default=90, help="turn rate cap, deg/s (default 90)")
    p.add_argument("--accel", type=float, default=0.5, help="m/s^2 (default 0.5)")
    p.add_argument("--accel-w", type=float, default=90, help="deg/s^2 (default 90)")
    p.add_argument("--beep", action="store_true", help="short beep on the chair when a phrase is not understood")
    args = p.parse_args()

    if args.list_mics:
        list_mics()
        return
    if not args.port:
        p.error("give the dongle port, \"auto\" or \"sim\"")
    args.speed = min(args.speed, args.max_speed)

    if args.port.lower() == "sim":
        dongle = SimDongle()
    else:
        from wheelchair_serial import Dongle
        dongle = Dongle(args.port)

    def on_message(line):
        print(f"    chair: {line}")
        if line.startswith("error chair stopped"):
            executor.stop("chair fault")

    dongle.on_message = on_message
    executor = Executor(dongle, args)
    executor.start()
    try:
        if args.type:
            run_typed(executor)
        else:
            run_voice(executor, args)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        time.sleep(0.1)
        dongle.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
