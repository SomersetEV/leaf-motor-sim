"""Analysis of continuous tractor logs: capture check, inertia fit, inverter
delivery, governor hunting and a harness replay (M7, plan sections 9 and 10).

    python analyse_tractor.py check    LOG
    python analyse_tractor.py fit      LOG [--win LABEL:T0:T1 ...] [-o fit.json] [--plot fit.png]
    python analyse_tractor.py inverter LOG [--win T0:T1]
    python analyse_tractor.py hunt     LOG [--win T0:T1] [--plot hunt.png]
    python analyse_tractor.py replay   LOG --win T0:T1 [--J --Tc --b --tau --Tmax --regenmax] [--plot replay.png]
    python analyse_tractor.py step     --pedal PCT [--kp --flt ...] [--J --Tc --b --tau --Tmax --regenmax]
    python analyse_tractor.py steps    LOG --win LABEL:T0:T1 [--win ...] [--min-dT NM]
    python analyse_tractor.py band     LOG --win LABEL:T0:T1 [--win ...]
    python analyse_tractor.py roadnoise LOG --win LABEL:T0:T1 [--win ...] [-o fit.json]

Written for the telematics logger after its 10 Nov fix, which keeps every
frame (14 Nov 2026 logs, docs/tractor/R4_2026-11-14.md). Times are seconds
from the first frame of the log, as loglib gives them; `check` lists the key-on
periods and the runs in them, to choose windows from. `check` also prints
wall-clock times when the log has a TIME_SYNC row.

check     Per-ID gaps against each ID's own period, the key-on periods (the
          Zombie's 0x1D4 present), logger losses inside them (0x4A1 counter
          breaks, gaps in 0x1D4), the settings and every run above 300 rpm.
          The telematics repo's check_canlog.py counts key-off time as loss.
fit       T_reported = J dw/dt + Tc + b w over each window, speeds above
          300 rpm, both sides through the same 5 Hz zero-phase filter. Uses
          reported torque (0x1DA): in neutral the inverter does not deliver
          the request, and the shaft follows the reported value (R2 0.98).
          The fit on the request is printed alongside for comparison. For D1,
          one window per gear (LABEL is the gear), fitted separately.
inverter  Reported against requested torque while the request has been steady
          for 150 ms, by request and speed band. In neutral the 14 Nov logs
          show a cap of about 25-30 Nm and no regen for small requests; in
          gear on 7 Nov the full request was delivered.
hunt      Every approach to revlim (speed rising through 98 % of it from
          below 60 % of it, or from the window start; D2 steps start at about
          1200 rpm): first peak, then from 2.5 s after the approach to the
          release, the speed range, peak to peak and the period.
replay    Runs the software-in-the-loop harness (tools/silport.py) with the
          window's logged pedal (PotUser), governor gains, regenmax and
          throtramp, on a plant given by --J/--Tc/--b and an inverter given by
          --tau (lag), --Tmax (symmetric cap) and --regenmax (overrides the
          logged value: 0 stands in for an inverter that gives no regen, which
          is exact for a P-only governor). If the shaft is turning at the
          window's start (a D2 run from a rolling start), a driver model first
          brings the harness shaft to that speed with the governor out of the
          way, then the logged inputs take over. Prints the hunt metrics of
          both runs side by side.
steps     J on the road, where `fit` fails: the gradient changes along a run
          and a 2-3 Hz road oscillation swamps dw/dt (road_2026-11-22.md).
          At every step of at least --min-dT in reported torque, speed is fitted
          with a straight line over 0.8 s either side (0.15 s clear of the
          step), and J = dT / d(dw/dt). Grade and drag barely change across
          a step, so they cancel. Prints each step and the median per LABEL.
band      RMS of speed and requested torque in the 1.5-4 Hz band, split into
          governor binding, driving (|T| > 10 Nm) and coasting (|T| < 1 Nm),
          above 1200 rpm, with the band's peak frequency. If the coasts carry
          as much as the binding stretches, the road drives the oscillation,
          not the governor.

The default plant is the neutral shaft, PTO out, fitted from the 14 Nov logs.
Needs the tools/ requirements; the replay needs g++ and the Zombie tree, as
silport.py does.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import lsq_linear
from scipy.signal import butter, filtfilt, find_peaks

TOOLS = Path(__file__).resolve().parents[2] / "tools"
sys.path.insert(0, str(TOOLS))
import loglib  # noqa: E402

RPM = np.pi / 30
REP = "INV_Status_1DA.ReportedTorque"
POT = "GOV_Speed_4A0.PotUser"
ERR = "GOV_Speed_4A0.GovSpeedErr"
BIND = "GOV_Terms_4A1.GovBinding"
GAINS = {"revlim": "GOV_Gains_4A2.Revlim", "govKp": "GOV_Gains_4A2.GovKp", "govKi": "GOV_Gains_4A2.GovKi",
         "govKd": "GOV_Gains_4A2.GovKd", "govImax": "GOV_State_4A3.GovImax", "govFlt": "GOV_State_4A3.GovFlt"}
ZPARAMS = {"regenmax": "GOV_State_4A3.Regenmax", "throtramp": "GOV_State_4A3.Throtramp"}
NM_PER_PCT = 2047 / 100 * 0.25   # pedal percent to request Nm (kT 0.25, plan V1)
FILT_HZ = 5.0
MIN_SEG_S = 2.0
TRIM_S = 0.3
W_MIN_RPM = 300.0
ARM = 0.6            # an approach to revlim starts below this share of it
JUNK_RPM = 16000.0   # the inverter's first 0x1DA frames after power-up read 16383 rpm
# Neutral, PTO out, 14 Nov 2026: "R4 second try" fit on reported torque
NEUTRAL = {"J": 0.0545, "Tc": 3.6, "b": 0.053}


def window(spec: str):
    """'T0:T1' or 'LABEL:T0:T1' -> (label, t0, t1)."""
    parts = spec.split(":")
    if len(parts) == 2:
        return f"{parts[0]}-{parts[1]}", float(parts[0]), float(parts[1])
    if len(parts) == 3:
        return parts[0], float(parts[1]), float(parts[2])
    raise argparse.ArgumentTypeError("window is T0:T1 or LABEL:T0:T1 (seconds)")


def load(path):
    """loglib.load, with the inverter's power-up junk speed (16383 rpm) blanked,
    and the 50 ms either side, which the grid interpolates from it."""
    log = loglib.load(path)
    junk = log.grid[loglib.SPEED].abs() >= JUNK_RPM
    log.junk = int(junk.sum())
    near = junk.astype(float).rolling(11, center=True, min_periods=1).max() > 0
    log.grid.loc[near, loglib.SPEED] = np.nan
    return log


def contiguous(mask: np.ndarray, min_len: int = 1):
    idx = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    return [(s, e) for s, e in zip(idx[::2], idx[1::2]) if e - s >= min_len]


# ---- check -----------------------------------------------------------------

def cmd_check(a):
    fr = loglib.read_frames(a.log)
    t, ids = fr.t, fr.can_id
    print(f"{a.log}: {len(t)} frames over {t[-1]:.1f} s"
          + ("" if fr.start_unix_s else "; no TIME_SYNC row, so times are from boot only"))
    print(f"\n{'ID':>6} {'frames':>7} {'from':>7} {'to':>7} {'period ms':>9}  gaps over 3 periods")
    for cid in np.unique(ids):
        ts = t[ids == cid]
        if len(ts) < 3:
            print(f"{cid:#6x} {len(ts):7d}")
            continue
        per = np.median(np.diff(ts))
        gi = np.flatnonzero(np.diff(ts) > 3 * per + 0.002)
        gaps = " ".join(f"[{ts[i]:.2f} +{ts[i + 1] - ts[i]:.2f} s]" for i in gi[:4]) + (" ..." if len(gi) > 4 else "")
        print(f"{cid:#6x} {len(ts):7d} {ts[0]:7.1f} {ts[-1]:7.1f} {per * 1000:9.0f}  {len(gi)} {gaps}")

    # Key-on periods: the Zombie's torque command present, split at gaps over 1 s
    tz = t[ids == 0x1D4]
    if not len(tz):
        print("\nno 0x1D4: the Zombie was never on")
        return 0
    cut = np.flatnonzero(np.diff(tz) > 1.0)
    spans = list(zip(np.r_[tz[0], tz[cut + 1]], np.r_[tz[cut], tz[-1]]))
    t4 = t[ids == 0x4A1]
    c4 = np.array([fr.data[i][7] for i in np.flatnonzero(ids == 0x4A1)]) if len(t4) else np.array([])

    def clock(x):
        if not fr.start_unix_s:
            return ""
        import datetime
        return datetime.datetime.fromtimestamp(fr.start_unix_s + x, datetime.timezone.utc).strftime(" (%H:%M:%S UTC)")
    print("\nKey-on periods (0x1D4 present) and logger losses inside them:")
    total_missing = 0
    for s0, s1 in spans:
        z = tz[(tz >= s0) & (tz <= s1)]
        dz = np.diff(z)
        m = (t4 >= s0) & (t4 <= s1)
        missing = int(np.sum((np.diff(c4[m].astype(int)) - 1) % 256)) if m.sum() > 1 else 0
        total_missing += missing
        print(f"  {s0:7.2f} - {s1:7.2f} s{clock(s0)}: 0x1D4 kept {len(z) / ((s1 - s0) / 0.01 + 1):6.1%}, "
              f"longest gap {dz.max() * 1000 if len(dz) else 0:.0f} ms, gaps over 25 ms {int(np.sum(dz > 0.025))}; "
              f"0x4A1 frames missing {missing}" + ("" if m.any() else " (GovLog off)"))
    print(f"  total 0x4A1 frames missing: {total_missing}")

    log = load(a.log)
    g = log.grid
    cols = [c for c in list(GAINS.values()) + list(ZPARAMS.values()) if c in g]
    if cols:
        s = g[cols].dropna(how="all").ffill()
        changed = s[(s.diff().abs().sum(axis=1) > 0) | (s.index == s.index[0])]
        print("\nSettings (0x4A2/0x4A3), and every change:")
        for ti, row in changed.iterrows():
            print(f"  {ti:7.2f} s: " + "  ".join(f"{c.split('.')[1]} {row[c]:g}" for c in cols))

    sp = g[loglib.SPEED].to_numpy(float)
    tt = g.index.to_numpy()
    fast = np.nan_to_num(np.abs(sp)) > W_MIN_RPM
    print(f"\nRuns above 300 rpm ({log.junk} samples of {JUNK_RPM:.0f} rpm or more at power-up left out):")
    print(f"  {'from':>7} {'to':>7} {'max rpm':>8} {'pedal % (p90)':>13} {'binding':>8}")
    for s, e in contiguous(fast, 20):
        pot = g[POT].iloc[s:e].to_numpy(float) if POT in g else np.array([np.nan])
        bind = g[BIND].iloc[s:e].mean() if BIND in g else np.nan
        print(f"  {tt[s]:7.2f} {tt[e - 1]:7.2f} {np.nanmax(np.abs(sp[s:e])):8.0f} "
              f"{np.nanpercentile(pot, 90) if np.isfinite(pot).any() else np.nan:13.1f} {bind:8.0%}")
    return 0


# ---- fit ---------------------------------------------------------------------

def slope_samples(g, t0, t1):
    """Filtered speed (rad/s), acceleration, reported and requested torque on
    every contiguous stretch of at least MIN_SEG_S in [t0, t1]."""
    s = g.loc[t0:t1]
    on = (s[loglib.SPEED].notna() & s[REP].notna() & s[loglib.REQ_RAW].notna()).to_numpy()
    b, a = butter(2, FILT_HZ * 2 * loglib.GRID_S)
    trim = int(TRIM_S / loglib.GRID_S)
    out = []
    for i0, i1 in contiguous(on, int(MIN_SEG_S / loglib.GRID_S)):
        d = s.iloc[i0:i1]
        w = filtfilt(b, a, d[loglib.SPEED].to_numpy(float) * RPM)
        acc = np.gradient(w, loglib.GRID_S)
        rep = filtfilt(b, a, d[REP].to_numpy(float))
        req = filtfilt(b, a, d[loglib.REQ_RAW].to_numpy(float) * 0.25)
        k = slice(trim, len(w) - trim)
        out.append(np.column_stack([d.index.to_numpy()[k], w[k], acc[k], rep[k], req[k]]))
    if not out:
        return np.empty((0, 5))
    x = np.vstack(out)
    return x[np.abs(x[:, 1]) > W_MIN_RPM * RPM]


def fit_jtb(x, col):
    """Bounded least squares of T = J a + sgn(w)(Tc + b|w|); col 3 reported, 4 requested."""
    w, acc, y = x[:, 1], x[:, 2], x[:, col]
    sg = np.sign(w)
    A = np.column_stack([acc, sg, sg * np.abs(w)])
    r = lsq_linear(A, y, bounds=(0, np.inf))
    res = y - A @ r.x
    return {"J": float(r.x[0]), "Tc": float(r.x[1]), "b": float(r.x[2]), "n": int(len(y)),
            "rms_nm": float(np.sqrt(np.mean(res ** 2))), "r2": float(1 - np.var(res) / np.var(y))}


def cmd_fit(a):
    log = load(a.log)
    g = log.grid
    wins = a.win or [("all", g.index[0], g.index[-1])]
    groups = {}
    for label, t0, t1 in wins:
        groups.setdefault(label, []).append(slope_samples(g, t0, t1))
    result = {}
    print(f"{'window':14s} {'torque':9s} {'n':>5} {'J kg.m2':>8} {'Tc Nm':>6} {'b Nm.s/rad':>10} "
          f"{'rms Nm':>6} {'R2':>5}  friction at 1000 / 1800 / 2200 rpm")
    for label, xs in groups.items():
        x = np.vstack(xs)
        if len(x) < 50:
            print(f"{label:14s} too few samples ({len(x)})")
            continue
        result[label] = {}
        for name, col in (("reported", 3), ("requested", 4)):
            f = fit_jtb(x, col)
            result[label][name] = f
            fr = " / ".join(f"{f['Tc'] + f['b'] * r * RPM:4.1f}" for r in (1000, 1800, 2200))
            print(f"{label:14s} {name:9s} {f['n']:5d} {f['J']:8.4f} {f['Tc']:6.2f} {f['b']:10.4f} "
                  f"{f['rms_nm']:6.2f} {f['r2']:5.2f}  {fr} Nm")
    if a.out:
        Path(a.out).write_text(json.dumps(result, indent=2))
        print("written", a.out)
    if a.plot and result:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 4.5))
        for k, (label, xs) in enumerate(groups.items()):
            x = np.vstack(xs)
            if label not in result:
                continue
            hold = x[np.abs(x[:, 2]) < 5]
            ax.plot(np.abs(hold[:, 1]) / RPM, np.sign(hold[:, 1]) * hold[:, 3], ".", ms=2, alpha=0.4,
                    color=f"C{k}", label=f"{label}: |dw/dt| < 5 rad/s2, reported")
            f = result[label]["reported"]
            r = np.linspace(0, 2600, 50)
            ax.plot(r, f["Tc"] + f["b"] * r * RPM, "-", color=f"C{k}",
                    label=f"{label} fit: J {f['J']:.3f}, {f['Tc']:.1f} Nm + {f['b'] * RPM * 1000:.2f} Nm/1000 rpm")
        ax.set_xlabel("rpm")
        ax.set_ylabel("Nm")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=100)
        print("written", a.plot)
    return 0


# ---- inverter ----------------------------------------------------------------

def cmd_inverter(a):
    g = load(a.log).grid
    if a.win:
        g = g.loc[a.win[1]:a.win[2]]
    req = g[loglib.REQ_RAW].to_numpy(float) * 0.25
    rep = g[REP].to_numpy(float)
    w = np.abs(g[loglib.SPEED].to_numpy(float))
    n = int(0.15 / loglib.GRID_S)
    steady = np.zeros(len(req), bool)
    for i in range(n, len(req)):
        seg = req[i - n:i + 1]
        steady[i] = np.isfinite(seg).all() and np.ptp(seg) < 1.5 and np.isfinite(rep[i]) and np.isfinite(w[i])
    print("Reported against requested torque, request steady for 150 ms:")
    print(f"  {'request Nm':>11} {'rpm':>11} {'n':>5} {'request':>8} {'reported':>8} {'ratio':>6}")
    for rl, rh in [(-60, -15), (-15, -5), (-5, 5), (5, 15), (15, 25), (25, 35), (35, 50), (50, 80), (80, 300)]:
        for wl, wh in [(300, 1000), (1000, 1600), (1600, 2000), (2000, 2600), (2600, 5000)]:
            m = steady & (req >= rl) & (req < rh) & (w >= wl) & (w < wh)
            if m.sum() >= 10:
                q, r = req[m].mean(), rep[m].mean()
                ratio = f"{r / q:6.2f}" if abs(q) > 5 else "     -"
                print(f"  {rl:4d}..{rh:<5d} {wl:4d}..{wh:<5d} {m.sum():5d} {q:8.1f} {r:8.1f} {ratio}")
    return 0


# ---- hunt --------------------------------------------------------------------

def episodes(t, speed, pot, revlim):
    """Approaches to revlim and what follows, up to the release. speed, pot and
    revlim are arrays on t; pot may be all NaN (harness: use the tractor's)."""
    out, armed, i, n = [], True, 0, len(t)   # armed at the start: a window may begin rolling
    while i < n:
        v = speed[i]
        if np.isfinite(v) and np.isfinite(revlim[i]):
            if v < ARM * revlim[i]:
                armed = True
            elif armed and v >= 0.98 * revlim[i]:
                armed = False
                ta = t[i]
                ref = np.nanmedian(pot[(t >= ta) & (t < ta + 3)]) if np.isfinite(pot).any() else np.nan
                j = i
                while j < n - 1:
                    j += 1
                    if speed[j] < ARM * revlim[j]:
                        break
                    if np.isfinite(ref) and ref > 0 and t[j] > ta + 0.5 and pot[j] < 0.5 * ref:
                        break
                te = t[j]
                first = (t >= ta) & (t <= ta + 1.5)
                hold = (t >= ta + 2.5) & (t <= te - 0.2) & np.isfinite(speed)
                e = {"approach": float(ta), "release": float(te), "first_peak": float(np.nanmax(speed[first])),
                     "pedal": float(ref), "min": np.nan, "max": np.nan, "p2p": np.nan, "period": np.nan}
                if hold.any() and t[hold][-1] - t[hold][0] >= 1.5:
                    x, th = speed[hold], t[hold]
                    pk, _ = find_peaks(x, distance=15, prominence=30)
                    e.update(min=float(x.min()), max=float(x.max()), p2p=float(x.max() - x.min()),
                             period=float(np.median(np.diff(th[pk]))) if len(pk) > 2 else np.nan)
                out.append(e)
                i = j
        i += 1
    return out


def print_episodes(eps, settings=None, label=""):
    print(f"{label}{'approach':>9} {'release':>8} {'pedal %':>7} {'first peak':>10} "
          f"{'held min':>8} {'max':>6} {'p2p':>5} {'period s':>8}" + ("  settings" if settings else ""))
    for k, e in enumerate(eps):
        st = ""
        if settings:
            st = "  " + " ".join(f"{n} {v:g}" for n, v in settings(e["approach"]).items())
        print(f"{label}{e['approach']:9.2f} {e['release']:8.2f} {e['pedal']:7.1f} {e['first_peak']:10.0f} "
              f"{e['min']:8.0f} {e['max']:6.0f} {e['p2p']:5.0f} {e['period']:8.2f}{st}")


def cmd_hunt(a):
    g = load(a.log).grid
    if a.win:
        g = g.loc[a.win[1]:a.win[2]]
    t = g.index.to_numpy()
    sp = g[loglib.SPEED].to_numpy(float)
    rl = g[loglib.REVLIM].ffill().bfill().to_numpy(float)
    pot = g[POT].ffill().to_numpy(float)
    eps = episodes(t, sp, pot, rl)

    def settings(ta):
        row = g.loc[:ta].ffill().iloc[-1]
        return {k: row[c] for k, c in (("Kp", GAINS["govKp"]), ("Ki", GAINS["govKi"]), ("flt", GAINS["govFlt"]),
                                       ("regenmax", ZPARAMS["regenmax"])) if c in g}
    print_episodes(eps, settings)
    if a.plot and (eps or a.win):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(13, 8), sharex=True)
        s = g if a.win else g.loc[eps[0]["approach"] - 3:eps[-1]["release"] + 2]
        ax[0].plot(s.index, s[loglib.SPEED], "k-", lw=0.6, label="speed (0x1DA)")
        ax[0].plot(s.index, s[loglib.REVLIM].ffill() - s[ERR], "C1-", lw=1, label="governor's filtered speed")
        ax[0].plot(s.index, s[loglib.REVLIM].ffill(), "r--", lw=0.6, label="revlim")
        ax[1].plot(s.index, s[loglib.REQ_RAW] * 0.25, "C0-", lw=0.7, label="request (0x1D4)")
        ax[1].plot(s.index, s[REP].rolling(5, center=True).mean(), "C2-", lw=0.9, label="reported (0x1DA), 50 ms mean")
        ax[2].plot(s.index, s[POT], "C3-", lw=0.8, label="pedal, PotUser %")
        ax[2].plot(s.index, s[BIND] * 5, "C7-", lw=0.6, label="governor binding (x5)")
        for axx, yl in zip(ax, ("rpm", "Nm", "")):
            axx.set_ylabel(yl)
            axx.grid(alpha=0.3)
            axx.legend(fontsize=7, loc="upper right")
        ax[2].set_xlabel("t, s from the first frame")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=90)
        print("written", a.plot)
    return 0


# ---- replay ------------------------------------------------------------------

def _speed_4b0(line: bytes):
    """ModelSpeed from a harness candump line '(t) can0 4B0#...', or None."""
    k = line.find(b" 4B0#")
    if k < 0:
        return None
    d = bytes.fromhex(line[k + 5:k + 9].decode())
    return int.from_bytes(d, "little", signed=True) * 0.5


def replay(g, a, log=print):
    """Runs the harness on the window's inputs. Returns (t, harness speed)."""
    from silport import SilPort, SilError
    t = g.index.to_numpy()
    pot = g[POT].ffill().bfill().to_numpy(float)
    inputs = {k: g[c].ffill().bfill().to_numpy(float) for k, c in GAINS.items() if c in g}
    zp = {k: g[c].ffill().bfill().to_numpy(float) for k, c in ZPARAMS.items() if c in g}
    if a.regenmax is not None:
        zp["regenmax"] = np.full(len(t), a.regenmax)
    w0 = float(np.abs(g[loglib.SPEED].dropna().iloc[0]))
    speeds = []
    with SilPort(a.zombie, pedal=0.0, warmup_s=0.0, log=lambda *x: None) as port, \
            open(a.out or os.devnull, "w") as f:
        last_w = [0.0]

        def drain(keep):
            while port.q:
                line = port.q.popleft()
                if line.startswith(b"("):
                    f.write(line.decode())
                    v = _speed_4b0(line)
                    if v is not None:
                        last_w[0] = v
                        if keep:
                            speeds.append(v)
                elif line.strip().startswith(b"err"):
                    raise SilError(line.decode().strip())

        def cmd(c, keep=False):
            port.write((c + "\n").encode())
            drain(keep)

        cmd("preset default")
        for k, v in (("J", a.J), ("Tc", a.Tc), ("b", a.b), ("c", 0), ("tau", a.tau), ("Tmax", a.Tmax),
                     ("Tregen", a.Tregen)):
            cmd(f"set {k} {v:g}")
        cmd("zset GovLog 1")
        cmd("canlog 1")
        if w0 > 50:
            # Driver model: governor out of the way, pedal from the known plant
            cmd("zset revlim 6000")
            cmd("zparam throtramp 100")
            ok_ticks, ticks, integ = 0, 0, 0.0
            while ok_ticks < 100 and ticks < 6000:
                w = last_w[0] * RPM
                err = w0 * RPM - w
                integ += err * loglib.GRID_S
                torque = a.J * (err + integ / 2.0) / 1.0 + a.Tc + a.b * w
                cmd(f"pedal {np.clip(torque / NM_PER_PCT, 0, 100):.2f}")
                port.sleep(loglib.GRID_S)
                drain(False)
                ok_ticks = ok_ticks + 1 if abs(last_w[0] - w0) < 15 else 0
                ticks += 1
            log(f"spin-up: harness at {last_w[0]:.0f} rpm for the logged {w0:.0f} rpm after {ticks / 100:.1f} s")
        last = {}
        for i in range(len(t)):
            for k, arr in list(inputs.items()) + list(zp.items()):
                v = float(arr[i])
                if np.isfinite(v) and last.get(k) != v:
                    cmd(f"zset {k} {v:g}" if k in GAINS else f"zparam {k} {v:g}")
                    last[k] = v
            p = round(float(pot[i]), 2)
            if np.isfinite(p) and last.get("pedal") != p:
                cmd(f"pedal {p:g}")
                last["pedal"] = p
            port.sleep(loglib.GRID_S)
            drain(True)
        cmd("canlog 0")
    v = np.array(speeds[:len(t)])
    return t[:len(v)], v


def cmd_replay(a):
    g = load(a.log).grid.loc[a.win[1]:a.win[2]]
    regen = "logged" if a.regenmax is None else f"{a.regenmax:g}"
    print(f"plant J {a.J:g} Tc {a.Tc:g} b {a.b:g}; inverter tau {a.tau:g} ms, Tmax {a.Tmax:g} Nm, "
          f"Tregen {a.Tregen:g} Nm, regenmax {regen}")
    t, vs = replay(g, a)
    vb = g[loglib.SPEED].to_numpy(float)[:len(t)]
    ok = np.isfinite(vb)
    print(f"speed, harness minus tractor: RMS {np.sqrt(np.mean((vs[ok] - vb[ok]) ** 2)):.0f} rpm")
    rl = g[loglib.REVLIM].ffill().bfill().to_numpy(float)[:len(t)]
    pot = g[POT].ffill().to_numpy(float)[:len(t)]
    print_episodes(episodes(t, vb, pot, rl), label="tractor  ")
    print_episodes(episodes(t, vs, pot, rl), label="harness  ")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(13, 4.5))
        ax.plot(t, vb, "k-", lw=0.8, label="tractor")
        ax.plot(t, vs, "C1-", lw=0.9, label=f"harness: tau {a.tau:g} ms, Tmax {a.Tmax:g} Nm, regenmax {regen}")
        ax.plot(t, rl, "r--", lw=0.6)
        ax.set_ylabel("rpm")
        ax.set_xlabel("t, s from the first frame")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=90)
        print("written", a.plot)
    return 0


def cmd_step(a):
    """A pedal step from rest, held, then released: a prediction for a run."""
    import pandas as pd
    t = np.round(np.arange(0, 0.5 + a.hold + 1.0, loglib.GRID_S), 2)
    pot = np.where((t >= 0.5) & (t < 0.5 + a.hold), a.pedal, 0.0)
    g = pd.DataFrame({POT: pot, loglib.SPEED: np.where(t == 0, 0.0, np.nan), loglib.REVLIM: a.revlim,
                      GAINS["govKp"]: a.kp, GAINS["govKi"]: a.ki, GAINS["govKd"]: a.kd,
                      GAINS["govImax"]: 100.0, GAINS["govFlt"]: a.flt,
                      ZPARAMS["regenmax"]: -20.0, ZPARAMS["throtramp"]: a.throtramp}, index=t)
    g[GAINS["revlim"]] = a.revlim
    tt, vs = replay(g, a)
    rl = np.full(len(tt), a.revlim)
    regen = "-20" if a.regenmax is None else f"{a.regenmax:g}"
    print(f"plant J {a.J:g} Tc {a.Tc:g} b {a.b:g}; inverter tau {a.tau:g} ms, Tmax {a.Tmax:g} Nm, "
          f"regenmax {regen}; govKp {a.kp:g} govKi {a.ki:g} govKd {a.kd:g} govFlt {a.flt:g}, "
          f"pedal {a.pedal:g} % for {a.hold:g} s")
    print_episodes(episodes(tt, vs, pot[:len(tt)], rl))
    return 0


# ---- steps -------------------------------------------------------------------

STEP_W = 0.8      # s of speed fitted either side of a torque step
STEP_GAP = 0.15   # s left clear either side of the step's centre


def torque_steps(g, t0, t1, min_dT):
    """[(t, rpm, T1, T2, a1, a2, J)] for every step in reported torque."""
    s = g.loc[t0:t1]
    t = s.index.to_numpy()
    rep = s[REP].to_numpy(float)
    w = s[loglib.SPEED].to_numpy(float) * RPM
    tm = np.convolve(np.nan_to_num(rep), np.ones(10) / 10, "same")
    tm[~np.isfinite(rep)] = np.nan
    n = 15                                   # 0.3 s change, centred
    d = np.full(len(t), np.nan)
    d[n:-n] = tm[2 * n:] - tm[:-2 * n]
    out, i = [], 0
    skip = int((STEP_GAP + STEP_W) / loglib.GRID_S)
    while i < len(t):
        if not (np.isfinite(d[i]) and abs(d[i]) >= min_dT):
            i += 1
            continue
        k = i + int(np.argmax(np.abs(np.nan_to_num(d[i:i + 40]))))
        fits = []
        for m in ((t >= t[k] - STEP_GAP - STEP_W) & (t < t[k] - STEP_GAP),
                  (t > t[k] + STEP_GAP) & (t <= t[k] + STEP_GAP + STEP_W)):
            m &= np.isfinite(w) & np.isfinite(rep)
            if m.sum() < 0.8 * STEP_W / loglib.GRID_S or np.min(np.abs(w[m])) < W_MIN_RPM * RPM:
                break
            fits.append((np.polyfit(t[m], w[m], 1)[0], float(np.mean(rep[m]))))
        if len(fits) == 2:
            (a1, T1), (a2, T2) = fits
            if abs(T2 - T1) >= min_dT and abs(a2 - a1) > 1e-3:
                out.append((t[k], w[k] / RPM, T1, T2, a1, a2, (T2 - T1) / (a2 - a1)))
        i = k + skip
    return out


def cmd_steps(a):
    g = load(a.log).grid
    groups = {}
    for label, t0, t1 in a.win:
        groups.setdefault(label, []).extend(torque_steps(g, t0, t1, a.min_dT))
    print(f"{'window':10s} {'t s':>8} {'rpm':>6} {'T1 Nm':>6} {'T2 Nm':>6} {'a1':>7} {'a2':>7} {'J':>6}")
    summary = []
    for label, rows in groups.items():
        for r in rows:
            print(f"{label:10s} {r[0]:8.2f} {r[1]:6.0f} {r[2]:6.1f} {r[3]:6.1f} {r[4]:7.2f} {r[5]:7.2f} {r[6]:6.2f}")
        j = np.array([r[6] for r in rows])
        j = j[(j > 0) & (j < 20)]
        if len(j):
            summary.append(f"{label:10s} J median {np.median(j):.2f} kg.m2, IQR {np.percentile(j, 25):.2f}-"
                           f"{np.percentile(j, 75):.2f}, {len(j)} steps")
    print("\n" + "\n".join(summary))
    return 0


# ---- band --------------------------------------------------------------------

def cmd_band(a):
    from scipy.signal import butter as _butter, sosfiltfilt, welch
    g = load(a.log).grid
    sos = _butter(2, [1.5, 4.0], "bandpass", fs=1 / loglib.GRID_S, output="sos")
    print(f"{'window':10s} {'state':>8} {'s':>5} {'speed rms rpm':>13} {'request rms Nm':>14} {'peak Hz':>7}")
    for label, t0, t1 in a.win:
        s = g.loc[t0:t1]
        sp = s[loglib.SPEED].to_numpy(float)
        req = s[loglib.REQ_RAW].to_numpy(float) * 0.25
        rep = s[REP].to_numpy(float)
        bind = s[BIND].ffill().to_numpy(float) > 0.5
        ok = np.isfinite(sp) & np.isfinite(req) & np.isfinite(rep) & (np.abs(np.nan_to_num(sp)) > 1200)
        acc = {"binding": [], "driving": [], "coasting": []}
        for i0, i1 in contiguous(ok, 300):
            bs, bq = sosfiltfilt(sos, sp[i0:i1]), sosfiltfilt(sos, req[i0:i1])
            inner = np.zeros(i1 - i0, bool)
            inner[50:-50] = True
            r, b = np.abs(rep[i0:i1]), bind[i0:i1]
            for k, m in (("binding", b), ("driving", ~b & (r > 10)), ("coasting", ~b & (r < 1))):
                if (m & inner).any():
                    acc[k].append((bs[m & inner], bq[m & inner], sp[i0:i1]))
        for k, v in acc.items():
            bs = np.concatenate([x[0] for x in v]) if v else np.array([])
            if len(bs) < 200:
                continue
            bq = np.concatenate([x[1] for x in v])
            x = max(v, key=lambda e: len(e[2]))[2]
            f, p = welch(x - np.convolve(x, np.ones(101) / 101, "same"), fs=1 / loglib.GRID_S,
                         nperseg=min(512, len(x)))
            m = (f > 1.0) & (f < 6.0)
            print(f"{label:10s} {k:>8} {len(bs) * loglib.GRID_S:5.0f} {np.sqrt(np.mean(bs ** 2)):13.1f} "
                  f"{np.sqrt(np.mean(bq ** 2)):14.1f} {f[m][np.argmax(p[m])]:7.2f}")
    return 0


# ---- roadnoise -----------------------------------------------------------------

def _hp_segments(g, t0, t1):
    """Speed above 1200 rpm on stretches of at least 4 s, through a 1 Hz
    zero-phase high-pass (rpm)."""
    s = g.loc[t0:t1, loglib.SPEED].to_numpy(float)
    b, a = butter(2, 1.0 * 2 * loglib.GRID_S, "high")
    ok = np.isfinite(s) & (np.abs(np.nan_to_num(s)) > 1200)
    return [filtfilt(b, a, s[i0:i1])[100:-100] for i0, i1 in contiguous(ok, 400)]


def _psd(segs, nper=256):
    from scipy.signal import welch
    acc, n = 0.0, 0
    for x in segs:
        if len(x) >= nper:
            f, p = welch(x, fs=1 / loglib.GRID_S, nperseg=nper)
            acc, n = acc + p * len(x), n + len(x)
    return f, acc / n


def cmd_roadnoise(a):
    """The simulator's band-limited speed noise (noise, noise_fc, noise_bw)
    fitted to the road oscillation: spectrum shape over 1-8 Hz on a log
    scale, level from the 1-8 Hz power, both through the same 1 Hz
    high-pass. Checks what gets through the governor's filter."""
    import simmodel as sm
    from scipy.signal import lfilter
    g = load(a.log).grid
    groups = {}
    for label, t0, t1 in a.win:
        groups.setdefault(label, []).extend(_hp_segments(g, t0, t1))
    rng = np.random.default_rng(5)
    white = rng.standard_normal(60000)
    b_hp, a_hp = butter(2, 1.0 * 2 * loglib.GRID_S, "high")
    out = {}
    print(f"{'window':10s} {'s':>4} {'1-8 Hz rms':>10} {'noise':>6} {'fc Hz':>6} {'bw Hz':>6} {'log err':>7}"
          f"   governor filter, tractor / model rpm: shift 4, shift 2")
    for label, segs in groups.items():
        segs = [x for x in segs if len(x) >= 256]
        if not segs:
            print(f"{label:10s} no stretch of 4 s above 1200 rpm")
            continue
        f, pt = _psd(segs)
        band = (f >= 1.0) & (f <= 8.0)
        best = None
        for fc in np.arange(1.5, 5.01, 0.1):
            for bw in np.arange(0.5, 5.01, 0.25):
                bb, aa, sd1 = sm.design_bandpass(fc, bw)
                x = filtfilt(b_hp, a_hp, lfilter(bb, aa, white) / sd1)
                fm, pm = _psd([x])
                r = np.log(pt[band]) - np.log(pm[band])
                c = float(np.mean(r))
                err = float(np.sqrt(np.mean((r - c) ** 2)))
                if best is None or err < best[0]:
                    best = (err, fc, bw, float(np.exp(c / 2)), pm * np.exp(c))
        err, fc, bw, sd, pm = best

        def gov(p, k):
            return float(np.sqrt(np.sum(p[1:] * sm.gov_filter_gain(f[1:], k) ** 2) * (f[1] - f[0])))
        rms = float(np.sqrt(np.sum(pt[band]) * (f[1] - f[0])))
        secs = sum(len(x) for x in segs) * loglib.GRID_S
        print(f"{label:10s} {secs:4.0f} {rms:10.1f} {sd:6.1f} {fc:6.1f} {bw:6.2f} {err:7.2f}"
              f"   {gov(pt, 4):5.1f} / {gov(pm, 4):5.1f}, {gov(pt, 2):5.1f} / {gov(pm, 2):5.1f}")
        out[label] = {"noise": round(sd, 1), "noise_fc": round(float(fc), 1), "noise_bw": float(bw),
                      "log_rms_err": err}
    if a.out:
        Path(a.out).write_text(json.dumps(out, indent=2))
        print("written", a.out)
    return 0


def plant_args(c):
    for k, v in NEUTRAL.items():
        c.add_argument(f"--{k}", type=float, default=v, help=f"plant (default {v}: neutral, PTO out)")
    c.add_argument("--tau", type=float, default=30.0, help="inverter torque lag, ms (default 30)")
    c.add_argument("--Tmax", type=float, default=280.0, help="inverter torque cap, Nm, both ways (default 280)")
    c.add_argument("--Tregen", type=float, default=1000.0,
                   help="plant regen limit, Nm (M5e; default 1000 = none). 0 is the neutral inverter")
    c.add_argument("--out", help="the harness's bus log (candump)")
    c.add_argument("--zombie", help="Stm32-vcu tree (default ZOMBIE_DIR or ../Stm32-vcu)")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check", help="capture check, key-on periods, settings, runs")
    c.add_argument("log")
    c = sub.add_parser("fit", help="J, Tc and b per window, on reported torque")
    c.add_argument("log")
    c.add_argument("--win", type=window, action="append", help="LABEL:T0:T1, repeatable; same LABEL fits together")
    c.add_argument("-o", "--out", help="JSON of the fits")
    c.add_argument("--plot", help="PNG of the friction line")
    c = sub.add_parser("inverter", help="reported against steady requested torque")
    c.add_argument("log")
    c.add_argument("--win", type=window)
    c = sub.add_parser("hunt", help="first peak and hunting at every approach to revlim")
    c.add_argument("log")
    c.add_argument("--win", type=window)
    c.add_argument("--plot")
    c = sub.add_parser("replay", help="the window through the harness, against the tractor")
    c.add_argument("log")
    c.add_argument("--win", type=window, required=True)
    plant_args(c)
    c.add_argument("--regenmax", type=float, help="Zombie regenmax for the whole run (default: as logged)")
    c.add_argument("--plot")
    c = sub.add_parser("step", help="predict a pedal step from rest in the harness")
    plant_args(c)
    c.add_argument("--pedal", type=float, required=True, help="pedal (PotUser) %%")
    c.add_argument("--hold", type=float, default=12.0, help="seconds the pedal is held (default 12)")
    c.add_argument("--kp", type=float, default=11.0)
    c.add_argument("--ki", type=float, default=0.0)
    c.add_argument("--kd", type=float, default=0.0)
    c.add_argument("--flt", type=float, default=4.0, help="govFlt (default 4)")
    c.add_argument("--revlim", type=float, default=2200.0)
    c.add_argument("--throtramp", type=float, default=1.0, help="as logged on the tractor (default 1)")
    c.add_argument("--regenmax", type=float, help="Zombie regenmax (default -20, the tractor's)")
    c = sub.add_parser("steps", help="J from steps in reported torque (road runs)")
    c.add_argument("log")
    c.add_argument("--win", type=window, action="append", required=True,
                   help="LABEL:T0:T1, repeatable; same LABEL pools its steps")
    c.add_argument("--min-dT", type=float, default=25.0, help="smallest torque step, Nm (default 25)")
    c = sub.add_parser("band", help="1.5-4 Hz speed and torque ripple by governor state")
    c.add_argument("log")
    c.add_argument("--win", type=window, action="append", required=True, help="LABEL:T0:T1, repeatable")
    c = sub.add_parser("roadnoise", help="fit the simulator's band noise to the road oscillation")
    c.add_argument("log")
    c.add_argument("--win", type=window, action="append", required=True,
                   help="LABEL:T0:T1, repeatable; same LABEL fits together")
    c.add_argument("-o", "--out", help="JSON of the fits")
    a = ap.parse_args(argv)
    return {"check": cmd_check, "fit": cmd_fit, "inverter": cmd_inverter, "hunt": cmd_hunt,
            "replay": cmd_replay, "step": cmd_step, "steps": cmd_steps, "band": cmd_band,
            "roadnoise": cmd_roadnoise}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
