#!/usr/bin/env python3
"""Tests for tools/voice.py: the phrase parser, and moves against the simulated chair.

    python tools/test_voice.py          # needs no hardware, microphone or Vosk
"""

import math
import os
import sys
import time
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import voice  # noqa: E402

PHRASES = [
    ("stop", ("stop",)),
    ("Stop!", ("stop",)),
    ("go forward", ("drive", 1, None)),
    ("go back", ("drive", -1, None)),
    ("go forward slowly", ("drive", 1, "slow")),
    ("go forward as fast as you can", ("drive", 1, "fast")),
    ("as fast as you can", ("drive", 1, "fast")),
    ("go forward 30 cm", ("line", 0.3, None)),
    ("go forward thirty centimeters", ("line", 0.3, None)),
    ("go forward thirty five centimeters", ("line", 0.35, None)),
    ("move back one and a half meters", ("line", -1.5, None)),
    ("forward one point five meters", ("line", 1.5, None)),
    ("forward a meter", ("line", 1.0, None)),
    ("back half a meter", ("line", -0.5, None)),
    ("drive forward two meters fast", ("line", 2.0, "fast")),
    ("forward one hundred and twenty centimeters", ("line", 1.2, None)),
    ("turn 20 degrees", ("spin", 20)),
    ("turn twenty degrees", ("spin", 20)),
    ("turn left twenty degrees", ("spin", -20)),
    ("turn a quarter", ("spin", 90)),
    ("turn a quarter to the left", ("spin", -90)),
    ("turn three quarters", ("spin", 270)),
    ("turn left", ("spin", -90)),
    ("turn right", ("spin", 90)),
    ("turn around", ("spin", 180)),
    ("turn counterclockwise ninety degrees", ("spin", -90)),
    ("turn a full circle", ("spin", 360)),
    ("keep turning left", ("spin_cont", -1)),
    ("turn in a circle of 3m diameter", ("circle", 3.0, None)),
    ("turn in a circle of three meters diameter", ("circle", 3.0, None)),
    ("circle left with a radius of two meters", ("circle", 4.0, -1)),
    ("drive in a circle", ("circle", None, None)),
    ("turn a bigger circle", ("circle_scale", voice.CIRCLE_SCALE)),
    ("smaller circle", ("circle_scale", 1 / voice.CIRCLE_SCALE)),
    ("draw a square of 1m", ("square", 1.0, 1)),
    ("square of two meters to the left", ("square", 2.0, -1)),
    ("stop and go continuously at a frequency of 1 hertz", ("pulse", 1.0)),
    ("stop and go", ("pulse", 1.0)),
    ("stop and go at two hertz", ("pulse", 2.0)),
    ("faster", ("speed_scale", voice.SPEED_SCALE)),
    ("slower please", ("speed_scale", 1 / voice.SPEED_SCALE)),
    ("hello there", None),
    ("", None),
    ("turn", None),
]


def test_parser():
    failures = 0
    for text, expected in PHRASES:
        got = voice.parse(text)
        ok = got == expected or (
            got and expected and got[0] == expected[0] and len(got) == len(expected)
            and all(abs(a - b) < 1e-9 if isinstance(a, float) else a == b for a, b in zip(got, expected)))
        if not ok:
            failures += 1
            print(f"FAIL parse({text!r}) = {got}, expected {expected}")
    print(f"parser: {len(PHRASES) - failures}/{len(PHRASES)} ok")
    return failures


def args(**kw):
    a = SimpleNamespace(speed=0.3, slow=0.15, max_speed=0.6, turn_rate=45, max_turn=90,
                        accel=0.5, accel_w=90, beep=False)
    a.__dict__.update(kw)
    return a


def run_sim(intent, seconds):
    dongle = voice.SimDongle(quiet=True)
    dongle.on_message = lambda line: None
    ex = voice.Executor(dongle, args())
    ex.start()
    time.sleep(0.2)
    ex.apply(intent)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and ex.move is not None:
        time.sleep(0.05)
    finished = ex.move is None
    time.sleep(0.6)  # let the chair come to rest
    ex.shutdown()
    dongle.close()
    return dongle, finished


def check(name, cond, detail):
    print(f"{'ok  ' if cond else 'FAIL'} {name}: {detail}")
    return 0 if cond else 1


def test_moves():
    f = 0
    d, done = run_sim(("line", 0.3, None), 10)
    dist = (d.dl + d.dr) / 2
    f += check("forward 30 cm", done and abs(dist - 0.3) < 0.03, f"travelled {dist:.3f} m")

    d, done = run_sim(("line", -1.0, None), 15)
    dist = (d.dl + d.dr) / 2
    f += check("back 1 m", done and abs(dist + 1.0) < 0.03, f"travelled {dist:.3f} m")

    d, done = run_sim(("spin", 20), 10)
    f += check("turn 20 deg", done and abs(d.h - 20) < 2.5, f"turned {d.h:.1f} deg")

    d, done = run_sim(("spin", -90), 10)
    f += check("turn left 90 deg", done and abs(d.h + 90) < 2.5, f"turned {d.h:.1f} deg")

    d, done = run_sim(("square", 0.5, 1), 40)
    f += check("square 0.5 m", done and math.hypot(d.x, d.y) < 0.1 and abs(d.h - 360) < 8,
               f"ended at x {d.x:.3f} y {d.y:.3f}, heading {d.h:.1f} deg")

    # Heartbeat: H at ~50 Hz the whole time.
    hs = sum(1 for line in d.sent if line == "H")
    f += check("heartbeat", hs > 40 * 15, f"{hs} H lines")

    # Continuous move, then stop.
    dongle = voice.SimDongle(quiet=True)
    ex = voice.Executor(dongle, args())
    ex.start()
    ex.apply(("circle", 3.0, None))
    time.sleep(2)
    w = dongle.w
    ex.apply(("stop",))
    time.sleep(0.6)
    f += check("circle 3 m", abs(w - math.degrees(0.3 / 1.5)) < 1, f"turn rate {w:.1f} deg/s while circling")
    f += check("stop", abs(dongle.v) < 0.01 and dongle.sent[-1] in ("H", "STOP"), f"speed after stop {dongle.v:.3f}")
    ex.shutdown()
    dongle.close()

    # Chair stops when the script dies (no more H).
    dongle = voice.SimDongle(quiet=True)
    ex = voice.Executor(dongle, args())
    ex.start()
    ex.apply(("drive", 1, None))
    time.sleep(1.5)
    ex.running = False  # simulate a hang: heartbeat stops, last V stays
    time.sleep(0.8)
    f += check("heartbeat loss", abs(dongle.v) < 0.02, f"speed {dongle.v:.3f} 0.8 s after the script hung")
    dongle.close()
    return f


if __name__ == "__main__":
    failures = test_parser() + test_moves()
    print("ALL OK" if not failures else f"{failures} FAILED")
    sys.exit(1 if failures else 0)
