"""Driveline stiffness, damping and backlash from a road log (M11).

`shaft` fits the two-mass model's motor speed to steps of 30 Nm or more in
reported torque; `gap` fits it to torque reversals. Both compare above 4 Hz, so
the 2.4-3.3 Hz road oscillation and the gradient drop out, over 0.8 s windows,
and print the RMS speed error in rpm: lower is better. The motor side is J 0.055
with 4.8 Nm of friction, as measured in neutral.

  .venv/Scripts/python docs/tractor/driveline_fit.py logs/session_0045.csv
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyse_tractor as at  # noqa: E402
import loglib  # noqa: E402

# gear: windows in session_0045, J (kg m2), road load (Nm); road_2026-11-22.md
GEARS = {"A": ([(36, 200), (773, 904)], 3.5, 37.0),
         "B": ([(268, 376), (545, 686)], 0.85, 25.0),
         "C": ([(697, 756), (1004, 1113)], 0.56, 22.0)}
JM, TM = 0.055, 4.8
H = 0.0005
RPM = 60 / (2 * np.pi)
SHIFTS = (-0.02, -0.01, 0.0, 0.01, 0.02)
KS = (40, 80, 150, 300, 600, 1200, 2500)
ZETAS = (0.05, 0.1, 0.2, 0.4, 0.8)
GAPS = (0, 3, 6, 10, 20, 30, 60)
SOS = butter(2, 4.0, "high", fs=100, output="sos")


def windows(g, gear, reversals):
    """(time, t, speed rad/s, torque) from 0.4 s before to 0.8 s after each event."""
    spans, j, tc = GEARS[gear]
    out = []
    for t0, t1 in spans:
        s = g.loc[t0:t1]
        sp, tq, t = (s[loglib.SPEED].to_numpy(float), s[at.REP].to_numpy(float), s.index.to_numpy())
        eq = tq - TM - JM * (tq - tc) / j  # torque through the shaft in steady contact
        last = -999
        for i in range(45, len(tq) - 85):
            w = slice(i - 40, i + 80)
            if i - last <= 80 or not (np.isfinite(sp[w]).all() and np.isfinite(tq[w]).all()):
                continue
            if sp[w].min() < 450:
                continue
            a, b = eq[i - 10:i].mean(), eq[i + 10:i + 30].mean()
            if (a * b < 0 and abs(b - a) > 15 and eq[i - 1] * eq[i] <= 0) if reversals \
                    else abs(tq[i + 5] - tq[i - 5]) >= 30:
                last = i
                out.append((t[i], t[w] - t[w][0], sp[w] / RPM, tq[w]))
    return out


def model(t, tq, j, tc, gap, k, z):
    jl, half = j - JM, np.radians(gap) / 2
    c = 2 * z * np.sqrt(k * JM * jl / j)
    tt = np.arange(int(t[-1] / H) + 1) * H
    ti = np.interp(tt, t, tq)
    s0 = ti[0] - TM - JM * (ti[0] - tc) / j
    x = np.copysign(half, s0) + s0 / k
    v = u = 0.0
    out = np.empty(len(tt))
    for i, m in enumerate(ti):
        d = v - u
        x += d * H
        s = max(0.0, k * (x - half) + c * d) if x > half else min(0.0, k * (x + half) + c * d) if x < -half else 0.0
        v += (m - TM - s) / JM * H
        u += (s - (tc - TM)) / jl * H
        out[i] = v
    return tt, out


def above4(t, x):
    a = np.c_[np.ones_like(t), t]
    return sosfiltfilt(SOS, x - a @ np.linalg.lstsq(a, x, rcond=None)[0])[25:85]


def rms(ev, j, tc, gap, k, z):
    r = []
    for _, t, w, tq in ev:
        tt, y = model(t, tq, j, tc, gap, k, z)
        r.append(min(np.mean((above4(t, w) - above4(t, np.interp(t - sh, tt, y))) ** 2) for sh in SHIFTS))
    return RPM * np.sqrt(np.mean(r))


def job(a):
    log, gear, what = a
    g = at.load(log).grid
    _, j, tc = GEARS[gear]
    ev = windows(g, gear, what == "gap")
    lines = [f"gear {gear}, {what}: {len(ev)} events; rpm RMS"]
    if what == "gap":
        for k, z in ((1200, 0.3), (300, 0.4)):
            lines.append(f"  k {k} zeta {z}: " + "  ".join(f"{q} deg {rms(ev, j, tc, q, k, z):.1f}" for q in GAPS))
    else:
        lines.append("  k \\ zeta " + "".join(f"{z:7}" for z in ZETAS))
        lines += [f"  {k:8} " + "".join(f"{rms(ev, j, tc, 0, k, z):7.1f}" for z in ZETAS) for k in KS]
    return "\n".join(lines)


if __name__ == "__main__":
    jobs = [(sys.argv[1], q, w) for w in ("shaft", "gap") for q in GEARS]
    with ProcessPoolExecutor(6) as ex:
        print("\n\n".join(ex.map(job, jobs)))
