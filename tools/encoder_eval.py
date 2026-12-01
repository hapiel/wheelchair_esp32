#!/usr/bin/env python3
"""Compares the wheel speed estimators on a telemetry recording.

Record with:   python tools/wheelchair_serial.py auto steps --log steps.csv
Analyse with:  python tools/encoder_eval.py steps.csv
               python tools/encoder_eval.py steps.csv --tune          # also search the best filter settings
               python tools/encoder_eval.py steps.csv --pll-bw 12     # try other settings offline

Requires numpy; plots need matplotlib (pip install numpy matplotlib).

How it scores: the raw position (unwrapped encoder counts) is exact. A centred difference of it
(position a little later minus position a little earlier) gives a speed with zero lag, which can only
be computed afterwards. Each real-time estimator is compared against that reference:

  rms     total error vs. the reference (lag + noise together): the number that matters
  lag     time shift that best lines the estimator up with the reference
  noise   what is left after removing that lag

The estimators below are an exact copy of src/receiver/encoders.cpp; keep the two in sync.
"""

import argparse
import math
import os
import sys

import numpy as np

COUNTS_PER_TURN = 4096
FIRMWARE_SAMPLE_PERIOD_S = 0.005
FILTERS = ["raw", "ref", "ema", "window", "pll"]

# ref filter constants (encoders.cpp)
REF_NOTCH_Q = 5.0
REF_MIN_FREQ = 0.1
REF_SPEED_ALPHA = 0.05
REF_MA_SAMPLES = 20
WINDOW_HISTORY = 64

DEFAULT_CONFIG = {
    "wheel_d": 0.285, "enc_ratio": 2.0, "track": 0.5397, "enc_dir_l": 1.0, "enc_dir_r": -1.0,
    "filter": 4.0, "ema_tau": 0.05, "window_s": 0.05, "pll_bw": 8.0,
}


# --- Loading -------------------------------------------------------------------


def load(path):
    config = dict(DEFAULT_CONFIG)
    notes = []
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("# config "):
                parts = line.split()
                if len(parts) >= 4:
                    try:
                        config[parts[2]] = float(parts[3])
                    except ValueError:
                        pass
            elif line.startswith("# note "):
                notes.append(line[7:])
            elif line.startswith("#") or line.startswith("pkt_seq"):
                continue
            else:
                rows.append([int(v) for v in line.split(",")])
    if not rows:
        sys.exit("No telemetry samples in the file.")
    a = np.array(rows, dtype=np.int64)
    data = {
        "seq": a[:, 0],
        "t_us": unwrap_u32(a[:, 1]),
        "count": [a[:, 2], a[:, 3]],
        "fw_speed": [a[:, 4] / 1000.0, a[:, 5] / 1000.0],
        "out": [a[:, 6] / 1000.0, a[:, 7] / 1000.0],
        "flags": a[:, 8],
        # velocity mode wheel targets (recordings from firmware with V; else None)
        "target": [a[:, 9] / 1000.0, a[:, 10] / 1000.0] if a.shape[1] >= 11 else None,
    }
    data["t"] = (data["t_us"] - data["t_us"][0]) * 1e-6
    return data, config, notes


def unwrap_u32(values):
    out = values.astype(np.int64).copy()
    steps = np.diff(out)
    wraps = np.cumsum(steps < -(1 << 31))
    out[1:] += wraps * (1 << 32)
    return out


# --- Estimators (copy of encoders.cpp) -------------------------------------------


class Notch:
    def __init__(self):
        self.x1 = self.x2 = self.y1 = self.y2 = 0.0

    def process(self, x, freq, fs):
        if freq < REF_MIN_FREQ or freq >= 0.45 * fs:
            self.x1 = self.x2 = x
            self.y1 = self.y2 = x
            return x
        omega = 2 * math.pi * freq / fs
        c = math.cos(omega)
        r = math.exp(-math.pi * freq / (REF_NOTCH_Q * fs))
        a1 = -2 * r * c
        a2 = r * r
        gain = (1 + a1 + a2) / (2 - 2 * c)
        b0, b1, b2 = gain, -2 * c * gain, gain
        y = b0 * x + b1 * self.x1 + b2 * self.x2 - a1 * self.y1 - a2 * self.y2
        self.x2, self.x1 = self.x1, x
        self.y2, self.y1 = self.y1, y
        return y


def estimate(counts, t_us, ok, cfg):
    """Runs all estimators over one wheel. Returns {name: speed in counts/s}."""
    n = len(counts)
    out = {f: np.zeros(n) for f in FILTERS}
    cur = {f: 0.0 for f in FILTERS}
    started = False
    prev_count = prev_us = 0
    ema = 0.0
    hist_c, hist_t = [], []
    pll_pos = pll_vel = 0.0
    ref_abs = 0.0
    notch = Notch()
    ma_len = 0
    ma_idx = 0
    ma_buf = [0.0] * REF_MA_SAMPLES
    omega = 2 * math.pi * cfg["pll_bw"]

    for i in range(n):
        c, tu = int(counts[i]), int(t_us[i])
        if not ok[i]:
            for f in FILTERS:
                out[f][i] = cur[f]
            continue
        if not started:
            started = True
            prev_count, prev_us = c, tu
            pll_pos = float(c)
            hist_c.append(c)
            hist_t.append(tu)
        else:
            dt = (tu - prev_us) * 1e-6
            if dt > 0:
                raw = (c - prev_count) / dt
                prev_count, prev_us = c, tu
                hist_c.append(c)
                hist_t.append(tu)
                if len(hist_c) > WINDOW_HISTORY:
                    hist_c.pop(0)
                    hist_t.pop(0)
                cur["raw"] = raw

                ema += (1 - math.exp(-dt / cfg["ema_tau"])) * (raw - ema)
                cur["ema"] = ema

                back = max(1, min(round(cfg["window_s"] / FIRMWARE_SAMPLE_PERIOD_S), len(hist_c) - 1))
                span = (tu - hist_t[-1 - back]) * 1e-6
                cur["window"] = (c - hist_c[-1 - back]) / span if span > 0 else raw

                pll_pos += pll_vel * dt
                err = c - pll_pos
                pll_pos += 2 * omega * err * dt
                pll_vel += omega * omega * err * dt
                cur["pll"] = pll_vel

                ref_abs += REF_SPEED_ALPHA * (abs(raw) - ref_abs)
                freq = (ref_abs / COUNTS_PER_TURN) / cfg["enc_ratio"]
                notched = notch.process(raw, freq, 1 / dt)
                ma_buf[ma_idx] = notched
                ma_idx = (ma_idx + 1) % REF_MA_SAMPLES
                ma_len = min(ma_len + 1, REF_MA_SAMPLES)
                cur["ref"] = sum(ma_buf[:ma_len]) / ma_len
        for f in FILTERS:
            out[f][i] = cur[f]
    return out


# --- Analysis --------------------------------------------------------------------


def smooth(x, dt, sigma_s):
    """Zero-phase Gaussian smoothing (no lag). NaN where the kernel runs off the ends."""
    k = max(1, int(round(3 * sigma_s / dt)))
    kernel = np.exp(-0.5 * (np.arange(-k, k + 1) * dt / sigma_s) ** 2)
    kernel /= kernel.sum()
    out = np.full(len(x), np.nan)
    if len(x) > 2 * k:
        out[k:-k] = np.convolve(x, kernel, mode="valid")
    return out


def score(est, ref, dt, sigma_s, max_lag_s=0.3):
    """rms: total error vs reference. lag: shift that best aligns the smoothed estimator with the
    reference (smoothing both the same way removes noise without moving anything in time).
    noise: the estimator's own jitter (estimator minus its smoothed self)."""
    valid = ~np.isnan(ref)
    rms = float(np.sqrt(np.mean((est[valid] - ref[valid]) ** 2)))
    est_s = smooth(est, dt, sigma_s)
    best_lag, best_err = 0, float("inf")
    for lag in range(0, int(max_lag_s / dt) + 1):
        e = est_s[lag:] - ref[:len(ref) - lag]
        e = e[~np.isnan(e)]
        err = float(np.mean(e ** 2))
        if err < best_err:
            best_lag, best_err = lag, err
    jitter = est - est_s
    noise = float(np.sqrt(np.nanmean(jitter ** 2)))
    return rms, best_lag * dt, noise


def steady_segment(ref, t, min_speed=0.08, min_len_s=2.0, tol=0.08):
    """Longest stretch where the reference speed stays within +-tol (relative) of its mean."""
    best = None
    start = None
    for i in range(len(ref)):
        v = ref[i]
        if start is not None:
            seg = ref[start:i + 1]
            m = np.mean(seg)
            if np.isnan(v) or abs(m) < min_speed or abs(v - m) > tol * abs(m):
                if best is None or (i - start) > (best[1] - best[0]):
                    best = (start, i)
                start = None
        if start is None and not np.isnan(v) and abs(v) >= min_speed:
            start = i
    if start is not None and (best is None or len(ref) - start > best[1] - best[0]):
        best = (start, len(ref))
    if best is None or t[best[1] - 1] - t[best[0]] < min_len_s:
        return None
    return best


def ripple(raw_speed, counts, t, seg, cfg, mpc):
    """Spectrum of the raw speed during a steady segment, and the magnet error: the part of the
    position that repeats with the encoder angle (fitted as 1x and 2x per encoder turn)."""
    a, b = seg
    v = raw_speed[a:b]
    dt = np.median(np.diff(t[a:b]))
    mean = float(np.mean(v))
    spec = np.abs(np.fft.rfft((v - mean) * np.hanning(len(v)))) / len(v) * 4
    freqs = np.fft.rfftfreq(len(v), dt)
    enc_hz = abs(mean / mpc) / COUNTS_PER_TURN
    wheel_hz = enc_hz / cfg["enc_ratio"]

    c = counts[a:b].astype(float)
    tt = t[a:b] - t[a]
    resid = c - np.polyval(np.polyfit(tt, c, 3), tt)  # remove the (slowly varying) motion
    ang = 2 * np.pi * np.mod(c, COUNTS_PER_TURN) / COUNTS_PER_TURN
    basis = np.column_stack([np.sin(ang), np.cos(ang), np.sin(2 * ang), np.cos(2 * ang), np.ones_like(ang)])
    coef, *_ = np.linalg.lstsq(basis, resid, rcond=None)
    h1 = float(np.hypot(coef[0], coef[1]))  # counts
    h2 = float(np.hypot(coef[2], coef[3]))
    order = np.argsort(ang)
    profile = (ang[order], resid[order], (basis @ coef)[order])
    return freqs, spec, enc_hz, wheel_hz, mean, h1, h2, profile


def odometry(dist_l, dist_r, track):
    dl, dr = np.diff(dist_l), np.diff(dist_r)
    ds, dth = (dl + dr) / 2, (dl - dr) / track
    heading = np.concatenate([[0], np.cumsum(dth)])
    mid = heading[:-1] + dth / 2
    x = np.concatenate([[0], np.cumsum(ds * np.cos(mid))])
    y = np.concatenate([[0], np.cumsum(ds * np.sin(mid))])
    return x, y, np.degrees(heading)


def evaluate_wheel(est_ms, ref, dt, sigma_s):
    return {f: score(est_ms[f], ref, dt, sigma_s) for f in FILTERS}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--ema-tau", type=float, help="override ema_tau (s)")
    ap.add_argument("--window-s", type=float, help="override window_s (s)")
    ap.add_argument("--pll-bw", type=float, help="override pll_bw (Hz)")
    ap.add_argument("--wheel-d", type=float, help="override wheel diameter (m)")
    ap.add_argument("--track", type=float, help="override track width (m)")
    ap.add_argument("--ref-sigma", type=float, default=0.015,
                    help="smoothing of the zero-lag reference, s (default 0.015)")
    ap.add_argument("--tune", action="store_true", help="search the best ema_tau / window_s / pll_bw")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    data, cfg, notes = load(args.csv)
    for key, val in (("ema_tau", args.ema_tau), ("window_s", args.window_s), ("pll_bw", args.pll_bw),
                     ("wheel_d", args.wheel_d), ("track", args.track)):
        if val is not None:
            cfg[key] = val

    t = data["t"]
    n = len(t)
    dts = np.diff(data["t_us"]) * 1e-6
    dt = float(np.median(dts))
    lost_pkts = int(np.sum(np.mod(np.diff(data["seq"]), 65536) > 1))
    gaps = int(np.sum(dts > 1.5 * dt))
    bad_reads = [int(np.sum((data["flags"] & bit) == 0)) for bit in (1, 2)]
    print(f"{n} samples, {t[-1]:.1f} s, sample period {dt * 1000:.2f} ms "
          f"({lost_pkts} lost packets, {gaps} time gaps), failed reads left/right: {bad_reads}")
    if abs(dt - FIRMWARE_SAMPLE_PERIOD_S) > 0.001:
        print("WARNING: not 200 Hz telemetry (TELEM fast); the offline estimators won't match the chair exactly.")
    print("Settings: " + ", ".join(f"{k}={v:g}" for k, v in cfg.items()))
    fw_filter = FILTERS[int(cfg["filter"])] if 0 <= cfg["filter"] < len(FILTERS) else "?"

    mpc = math.pi * cfg["wheel_d"] / (COUNTS_PER_TURN * cfg["enc_ratio"])
    dirs = [cfg["enc_dir_l"], cfg["enc_dir_r"]]
    names = ["left", "right"]
    wheel = []
    for i in range(2):
        counts = data["count"][i]
        ok = (data["flags"] & (1 << i)) != 0
        est = estimate(counts, data["t_us"], ok, cfg)
        m = mpc * dirs[i]
        est_ms = {f: est[f] * m for f in FILTERS}
        dist = (counts - counts[0]) * m
        ref = smooth(est_ms["raw"], dt, args.ref_sigma)
        wheel.append({"counts": counts, "ok": ok, "est": est_ms, "dist": dist, "ref": ref})

    # --- distance / odometry
    x, y, heading = odometry(wheel[0]["dist"], wheel[1]["dist"], cfg["track"])
    print(f"\nDistance: left {wheel[0]['dist'][-1]:+.3f} m, right {wheel[1]['dist'][-1]:+.3f} m. "
          f"Odometry end: x {x[-1]:+.3f} m, y {y[-1]:+.3f} m, heading {heading[-1]:+.1f} deg")
    for i in range(2):
        driven = data["out"][i] > 0.05
        if np.any(driven) and np.any(~np.isnan(wheel[i]["ref"][driven])):
            if np.nanmean(wheel[i]["ref"][driven]) < 0:
                print(f"NOTE: {names[i]} wheel runs backwards on positive motor output: "
                      f"flip enc_dir_{names[i][0]} (SET enc_dir_{names[i][0]} {-dirs[i]:g}), "
                      f"or the motor wiring is reversed.")

    # --- firmware vs. offline copy
    if fw_filter in FILTERS and n > 60:
        for i in range(2):
            diff = np.abs(data["fw_speed"][i] - wheel[i]["est"][fw_filter])[50:]
            print(f"Check: chair's '{fw_filter}' vs offline copy, {names[i]}: max difference "
                  f"{np.max(diff) * 1000:.1f} mm/s (should be ~1 unless settings were overridden)")

    # --- scores
    print(f"\nSpeed estimators vs. zero-lag reference (mm/s, ms). Chair is using '{fw_filter}'.")
    print(f"{'':8}" + "".join(f"{h:>30}" for h in ("left: rms  lag  noise", "right: rms  lag  noise")))
    results = [evaluate_wheel(wheel[i]["est"], wheel[i]["ref"], dt, args.ref_sigma) for i in range(2)]
    for f in FILTERS:
        line = f"{f:8}"
        for i in range(2):
            rms, lag, noise = results[i][f]
            line += f"{rms * 1000:16.1f} {lag * 1000:5.0f} {noise * 1000:6.1f}"
        print(line)
    best = min(FILTERS, key=lambda f: results[0][f][0] + results[1][f][0])
    print(f"Lowest total error: {best}")

    if args.tune:
        print("\nTuning (sum of left+right rms, mm/s):")
        for key, values, filt in (("pll_bw", [2, 3, 4, 6, 8, 10, 12, 15, 20], "pll"),
                                  ("ema_tau", [0.01, 0.02, 0.03, 0.05, 0.08, 0.12, 0.2], "ema"),
                                  ("window_s", [0.01, 0.02, 0.03, 0.05, 0.08, 0.12, 0.2], "window")):
            row = []
            for v in values:
                c2 = dict(cfg)
                c2[key] = v
                total = 0
                for i in range(2):
                    e = estimate(wheel[i]["counts"], data["t_us"], wheel[i]["ok"], c2)[filt] * mpc * dirs[i]
                    total += score(e, wheel[i]["ref"], dt, args.ref_sigma)[0]
                row.append((total * 1000, v))
            print(f"  {key:9}" + "  ".join(f"{v:g}:{e:.0f}" for e, v in row) +
                  f"   -> best {min(row)[1]:g}")

    # --- velocity mode tracking
    if data["target"] is not None and any(np.any(data["target"][i] != 0) for i in range(2)):
        print("\nVelocity mode (V): how well each wheel follows its target (only while a target is set)")
        for i in range(2):
            tgt = data["target"][i]
            active = tgt != 0
            err = wheel[i]["ref"][active] - tgt[active]
            err = err[~np.isnan(err)]
            # position error: integral of (target - speed) since the target became active
            print(f"  {names[i]:5}: speed error rms {np.sqrt(np.mean(err ** 2)) * 1000:6.1f} mm/s, "
                  f"max {np.max(np.abs(err)) * 1000:6.1f} mm/s over {np.sum(active) * dt:.1f} s")
        both = (data["target"][0] != 0) | (data["target"][1] != 0)
        # heading the targets asked for vs. what the wheels did
        tl, tr = data["target"]
        want = np.cumsum((tl - tr) * dt) / cfg["track"]
        got = np.radians(heading)
        if np.any(both):
            print(f"  heading drift vs. the targets at the end: {np.degrees(got[-1] - want[-1]):+.1f} deg")

    # --- ripple
    rip = []
    for i in range(2):
        seg = steady_segment(wheel[i]["ref"], t)
        if seg is None:
            rip.append(None)
            print(f"\n{names[i]}: no steady-speed stretch of 2 s found; no ripple analysis.")
            continue
        r = ripple(wheel[i]["est"]["raw"], wheel[i]["counts"], t, seg, cfg, mpc)
        freqs, spec, enc_hz, wheel_hz, mean, h1, h2, _ = r
        rip.append((seg,) + r)
        lo = freqs > 0.3
        peak_f = freqs[lo][np.argmax(spec[lo])]
        print(f"\n{names[i]} at {mean:+.2f} m/s ({t[seg[0]]:.1f}-{t[seg[1] - 1]:.1f} s): strongest speed ripple "
              f"{peak_f:.2f} Hz (wheel turn = {wheel_hz:.2f} Hz, encoder turn = {enc_hz:.2f} Hz).")
        print(f"  magnet error, once per encoder turn: +-{h1:.1f} counts = +-{h1 * mpc * 1000:.2f} mm at the wheel; "
              f"twice per turn: +-{h2:.1f} counts = +-{h2 * mpc * 1000:.2f} mm")

    if args.no_plot:
        return
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("\n(pip install matplotlib for plots)")
        return

    base = os.path.splitext(args.csv)[0]
    colors = {"raw": "#bbbbbb", "ref": "tab:orange", "ema": "tab:green", "window": "tab:purple", "pll": "tab:blue"}

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(13, 9))
    for i in range(2):
        ax = axes[i]
        for f in FILTERS:
            ax.plot(t, wheel[i]["est"][f], color=colors[f], lw=0.6 if f == "raw" else 1.1, label=f)
        ax.plot(t, wheel[i]["ref"], "k--", lw=1, label="reference (zero lag)")
        if data["target"] is not None and np.any(data["target"][i] != 0):
            ax.plot(t, data["target"][i], color="tab:olive", lw=1.5, label="V target")
        ax.set_ylabel(f"{names[i]} m/s")
        ax2 = ax.twinx()
        ax2.plot(t, data["out"][i], color="tab:red", lw=0.8, alpha=0.5)
        ax2.set_ylabel("motor output", color="tab:red")
        ax2.set_ylim(-1.05, 1.05)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right", ncol=6, fontsize=8)
    axes[2].plot(t, heading, label="heading deg")
    axes[2].set_ylabel("heading deg")
    ax3 = axes[2].twinx()
    ax3.plot(t, (wheel[0]["dist"] + wheel[1]["dist"]) / 2, color="tab:green", label="distance m")
    ax3.set_ylabel("distance m", color="tab:green")
    axes[2].set_xlabel("time s")
    axes[2].grid(alpha=0.3)
    fig.suptitle(os.path.basename(args.csv) + " - zoom in on a step to see lag and noise")
    fig.tight_layout()
    fig.savefig(base + "_speed.png", dpi=120)

    if any(r is not None for r in rip):
        fig2, ax = plt.subplots(2, 2, figsize=(13, 7))
        for i, r in enumerate(rip):
            if r is None:
                continue
            seg, freqs, spec, enc_hz, wheel_hz, mean, h1, h2, profile = r
            ax[0][i].plot(freqs, spec * 1000)
            for fq, lbl, c in ((wheel_hz, "wheel turn", "tab:green"), (enc_hz, "encoder turn", "tab:red"),
                               (2 * enc_hz, "2x encoder", "tab:purple")):
                ax[0][i].axvline(fq, color=c, ls="--", label=lbl)
            ax[0][i].set_xlim(0, max(10, 4 * enc_hz))
            ax[0][i].set_title(f"{names[i]}: raw speed spectrum at {mean:+.2f} m/s")
            ax[0][i].set_xlabel("Hz")
            ax[0][i].set_ylabel("amplitude mm/s")
            ax[0][i].legend(fontsize=8)
            ang, resid, fit = profile
            ax[1][i].plot(np.degrees(ang), resid, ".", ms=1, alpha=0.3, label="position residual")
            ax[1][i].plot(np.degrees(ang), fit, "r-", label="fitted magnet error")
            ax[1][i].set_title(f"{names[i]}: position error vs encoder angle")
            ax[1][i].set_xlabel("encoder angle deg")
            ax[1][i].set_ylabel("counts")
            ax[1][i].legend(fontsize=8)
            for a in (ax[0][i], ax[1][i]):
                a.grid(alpha=0.3)
        fig2.tight_layout()
        fig2.savefig(base + "_ripple.png", dpi=120)

    print(f"\nPlots saved as {base}_speed.png" + (f" and {base}_ripple.png" if any(r is not None for r in rip) else ""))
    plt.show()


if __name__ == "__main__":
    main()
