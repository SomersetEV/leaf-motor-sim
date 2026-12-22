"""Scores the bus logs of the M10 bench scripts (scripts/m10_*.yaml).

    python m10_check.py speed_on bus.log
    python m10_check.py exits bus.log
    python m10_check.py loads bus.log
    python m10_check.py easing bus.log
    python m10_check.py tregen bus.log     # scripts/m5e_tregen.yaml

The same checks serve the board and the harness (--port sil): they use only
the marks the script sends, the Zombie's log frames and the model's. Pot
positions are read from the log, so the pot need not be exact. Exits are
scored if they happened; a switch that isn't wired shows as "not seen", which
is not a failure. Prints one line per check and exits 1 if any fails.
"""

from __future__ import annotations

import argparse
import sys

import numpy as np

import loglib

SP, TGT = "SPD_Fast_4A4.SpdSetpoint", "SPD_Fast_4A4.SpdTarget"
OUT, MODEL, REQ = "SPD_Fast_4A4.SpdOut", "SIM_Fast_4B0.ModelSpeed", "SIM_Fast_4B0.TorqueReq"
PCT_NM = 5.12  # 1 % of the 0x1D4 full scale


class Check:
    def __init__(self, path):
        self.log = loglib.load(path)
        ev = self.log.raw["SIM_Event_4B2"]
        ev = ev[ev.Event == 1]
        self.marks = {int(v): float(t) for v, t in zip(ev.EventValue, ev.t)}
        self.fails = 0
        terms = self.log.raw["GOV_Terms_4A1"]
        count = next(c for c in terms.columns if "ount" in c)
        self.say("no 0x4A1 frames lost", loglib.counter_gaps(terms[count].to_numpy()) == 0, "")

    def say(self, what, ok, detail):
        ok = None if ok is None else bool(ok)
        self.fails += ok is False
        print(f"{'----' if ok is None else 'PASS' if ok else 'FAIL'}  {what}{': ' + detail if detail else ''}")

    def win(self, a, b, col, da=0.0, db=0.0):
        g = self.log.grid[col]
        t0 = self.marks[a] + da if isinstance(a, int) else a
        t1 = self.marks[b] + db if isinstance(b, int) else b
        return g[(g.index >= t0) & (g.index < t1)].to_numpy()


def speed_on(c: Check):
    for m in (1, 2, 3):
        sp, v, tgt = (c.win(m, m + 1, x, 6) for x in (SP, MODEL, TGT))
        err = float(np.mean(v - sp))
        c.say(f"hold {m}", abs(err) < 5 and np.ptp(v) < 20 and np.ptp(tgt) < 30,
              f"target {tgt.mean():.0f}, speed {v.mean():.0f} rpm, error {err:+.1f}, p2p {np.ptp(v):.1f}")
    s = c.log.raw["SPD_Fast_4A4"]
    t, sp = s.t.to_numpy(), s.SpdSetpoint.to_numpy()
    k = 20  # over 200 ms
    rate = (sp[k:] - sp[:-k]) / (t[k:] - t[:-k])
    c.say("setpoint ramps within limits", rate.max() < 1550 and rate.min() > -2070,
          f"up {rate.max():.0f}, down {rate.min():.0f} rpm/s (spdrampup 1500, spdrampdn 2000)")
    c.say("speed never above revlim", c.log.grid[MODEL].max() < 2200, f"highest {c.log.grid[MODEL].max():.0f} rpm")
    end = c.win(4, 5, MODEL, 10)
    c.say("stops on pedal lift", end.max() < 30, f"{end.max():.0f} rpm 10 s after the mark")


def exits(c: Check):
    raw = c.log.raw["SPD_Slow_4A5"]

    def slow(a, b, col):
        r = raw[(raw.t >= c.marks[a]) & (raw.t < c.marks[b])]
        return r[col].to_numpy()

    for a, code, reason in ((1, 1, "brake"), (3, 3, "neutral")):
        x = slow(a, a + 1, "SpdExit")
        if code not in x:
            c.say(reason, None, "not seen (switch not wired?)")
            continue
        # From the first tick the exit is logged: the request must be zero, or
        # for the brake torque mode's braking request, never driving
        r = raw[(raw.t >= c.marks[a]) & (raw.SpdExit == code)].t.iloc[0]
        f = c.log.raw["SPD_Fast_4A4"]
        req = c.win(float(r) + 0.03, a + 1, REQ)
        ok = req.max() <= 0.5 and (code == 1 or req.min() >= -0.5)
        c.say(reason, ok, f"SpdExit {code}, request {req.min():.1f} to {req.max():.1f} Nm while held")
        integ = f[(f.t >= r) & (f.t < c.marks[a + 1])].SpdInt.abs().max()
        c.say(f"{reason}: integral cleared", integ < 0.02, f"{integ:.2f} %")
        back, v = c.win(a + 1, a + 2, SP, 6), c.win(a + 1, a + 2, MODEL, 6)
        c.say(f"{reason}: resumes", abs(np.mean(v - back)) < 5 and np.ptp(v) < 20, f"speed {v.mean():.0f} rpm")
        peak = c.win(a + 1, a + 2, MODEL).max()
        c.say(f"{reason}: no lurch on resuming", peak < back.mean() * 1.15, f"peak {peak:.0f} rpm")
    held = raw[raw.SpdModeHeld == 1]
    c.say("mode change waits while turning", len(held) > 0 and held.t.iloc[0] < c.marks[6],
          f"SpdModeHeld from {held.t.iloc[0]:.1f} s" if len(held) else "never held")
    if len(held):
        v = c.win(5, 6, MODEL, 1)
        c.say("still in speed mode meanwhile", (slow(5, 6, "SpdActive") == 1).all() and np.ptp(v) < 20,
              f"speed {v.mean():.0f} rpm")
        # The Zombie sends 0x4A5 only in speed mode, so the frames stop there
        rpm = float(np.interp(raw.t.max(), c.log.grid.index, c.log.grid[MODEL]))
        c.say("changes at standstill", c.marks[6] < raw.t.max() < c.marks[7] - 1 and rpm < 80,
              f"last speed-mode frame at {rpm:.0f} rpm")


def loads(c: Check):
    sp = c.win(1, 2, SP).mean()
    v = c.win(1, 2, MODEL)
    late = c.win(1, 2, MODEL, 5)
    c.say("60 Nm load step held", abs(late.mean() - sp) < 5, f"dips {sp - v.min():.0f} rpm, then {late.mean() - sp:+.1f}")
    v = c.win(2, 3, MODEL)
    late = c.win(2, 3, MODEL, 5)
    c.say("load off", abs(late.mean() - sp) < 5 and v.max() < 2200, f"rises {v.max() - sp:.0f} rpm, peak {v.max():.0f}")
    v, q = c.win(3, 4, MODEL, 5), c.win(3, 4, REQ, 5)
    c.say("baler pulses", v.max() < 2200 and q.max() < 280,
          f"mean {v.mean() - sp:+.0f} rpm, p2p {np.ptp(v):.0f} rpm, request {q.min():.0f} to {q.max():.0f} Nm")


def easing(c: Check):
    def stats(a):
        v, q = c.win(a, a + 1, MODEL), c.win(a, a + 1, REQ)
        return np.ptp(v), float(np.sqrt(np.mean(np.diff(q) ** 2))), int(np.sum(np.diff(np.sign(q)) != 0))
    off, on = stats(1), stats(3)
    fmt = "speed p2p {:.0f} rpm, request jitter {:.1f} Nm, {} torque reversals in 12 s"
    c.say("easing off (hunts)", None, fmt.format(*off))
    c.say("easing on", on[0] < 0.5 * off[0] and on[0] < 250, fmt.format(*on))


def tregen(c: Check):
    took = []
    for m in (1, 2):
        g = c.log.grid[c.log.grid.index >= c.marks[m]].iloc[:4000]
        v, q = g[MODEL], g["SIM_Fast_4B0.TorqueMotor"]
        slow = v[v < 500]
        took.append(slow.index[0] - c.marks[m] if len(slow) else float("inf"))
        low = float(q.min())
        c.say("no limit" if m == 1 else "Tregen 5", low < -20 if m == 1 else -5.3 <= low <= -4,
              f"motor torque down to {low:.1f} Nm, {v.iloc[0]:.0f} to 500 rpm in {took[-1]:.1f} s")
    c.say("limited lift takes longer", took[1] > 2 * took[0], "")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step", choices=("speed_on", "exits", "loads", "easing", "tregen"))
    ap.add_argument("log")
    a = ap.parse_args(argv)
    c = Check(a.log)
    globals()[a.step](c)
    print("PASS" if not c.fails else f"FAIL ({c.fails})")
    return 1 if c.fails else 0


if __name__ == "__main__":
    sys.exit(main())
