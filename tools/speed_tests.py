"""Speed-mode tests S1-S10 (plan section 14) in the software-in-the-loop harness.

Runs the Zombie's speed mode (branch speed-mode, src/speedmode.cpp) against
the simulator's own tick, one fresh harness process per test, and scores each
run against the plan's pass criteria. Those criteria are starting targets for
Ben to adjust; they sit in CRITERIA below.

    python tools/speed_tests.py --zombie ../Stm32-vcu-speed-mode
    python tools/speed_tests.py --only S1,S3 --set spdkp=3 --set spdki=2

Writes, into --out (default docs/bench/results/<date>_speed_harness):

    results.csv   one metrics row per test (and per S8 latency)
    summary.md    the table, pass or fail, and what each test could not cover
    S*.log        each run's bus log (candump; loglib and the DBC read it)

Backlash is off unless asked for (--sim backlash=5; docs/bench/M11_*).
What the harness cannot do yet (plan M11): a
two-channel pedal (pedal fault is the pedal read failing), and the pedal on
the bench Zombie's analogue input. The harness's driver commands (pedal ramp,
brake, dir, drop1da) stand in for the simulator additions until then.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loglib  # noqa: E402
import silport  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
TICK_S = 0.01

SPEED = "SIM_Fast_4B0.ModelSpeed"    # true shaft speed, no noise or report delay
TMOTOR = "SIM_Fast_4B0.TorqueMotor"
POTNOM = "GOV_Speed_4A0.Potnom"      # final request, %
SP = "SPD_Fast_4A4.SpdSetpoint"
TARGET = "SPD_Fast_4A4.SpdTarget"
SPDINT = "SPD_Fast_4A4.SpdInt"
SPDOUT = "SPD_Fast_4A4.SpdOut"
EXIT = "SPD_Slow_4A5.SpdExit"
WINDUP = "SPD_Slow_4A5.SpdWindup"
FADE = "SPD_Slow_4A5.SpdZeroFade"
HELD = "SPD_Slow_4A5.SpdModeHeld"
APPLIED = "SPD_Slow_4A5.Throtmode"

# Zombie settings the tests rely on (tractor governor setup otherwise, from
# tools/sil/zombie_side.cpp). spdmax is revlim - 100, not the placeholder 3000.
REGENMAX = -30.0
REGENRPM = 1500.0
REGENENDRPM = 100.0
REVLIM = 2200.0                       # the tractor's, as zombie_side.cpp sets it
SPDMAX_MARGIN = 100.0                 # spdmax = revlim - this (Ben, 21 Dec 2026: M10 doc,
SPDMAX = REVLIM - SPDMAX_MARGIN       # "Setpoint and revlim"), so the governor stays a backstop
# Plants (Ben, 21 Dec 2026: neutral is rarely used, so tune for the gears).
# S1 and S2 run on the lightest measured gear, S1A repeats S1 on the heaviest,
# both with the road noise off, as is S6; S11 records what the road noise does.
LIGHT = "road_c"                      # 4 low, J 0.56 (22 Nov road runs)
HEAVY = "road_a"                      # 5 high, J 3.5
NOISE_OFF = ("set noise 0",)
# PTO work in a low gear (Ben, 21 Dec 2026: "PTO work in lower gears will
# require more constant torque like gear A"). What slows the loop is inertia,
# not steady torque, so the PTO plant is gear C plus the implement's inertia as
# the motor sees it: J at the PTO shaft / 3.33^2 (1800 motor rpm = 540 PTO).
# PLACEHOLDER until P1 or the implement's flywheel figure: 1.0 kg m2 at the
# motor is about 11 kg m2 at the PTO shaft.
PTO_IMPL_J = 1.0
# S10: was "no more peak torque than torque mode". Holding speed tighter takes
# more torque, so Ben made it a fixed limit (22 Dec 2026); the motor gives 280 Nm.
S10_PEAK_NM = 200.0
PTO_GEAR_J = 0.56                     # road_c
PTO_PLANT = "road_c"
NM_PER_PCT = 2047 * 0.25 / 100        # torque % to Nm: 0x1D4 full scale, kT (plan V1)

# Plan section 14 pass criteria (starting targets, Ben's to adjust)
CRITERIA = {
    "S1": "overshoot <= 25 % of the step; within 25 rpm from 1.5 s after the ramp ends",
    "S2": "pedal 0 -> 100 % in 5 s: tracking error <= 100 rpm during the ramp; no oscillation after (p2p <= 30 rpm)",
    "S3": "sag <= 150 rpm; back within 25 rpm 1 s after the load ramp ends; <= 2 cycles",
    "S4": "holds within 50 rpm on regen; request never below the tapered regen limit",
    "S5": "overshoot after release <= 5 % of setpoint; windup flag set during the derate",
    "S6": "one torque sign change per lift-off; fades below spdzero; no chatter at 2-4 % pedal",
    "S7": "zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged",
    "S1A": "S1 on the heaviest gear: overshoot <= 30 % of the step; within 25 rpm in 3 s",
    "S8": "S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin",
    "S9": "refused and flagged at 1000 rpm; accepted at standstill with no torque step",
    "S11": "recorded only: shaft ripple and request jitter from the road noise at 1500 rpm",
    "S10": "speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm",
}
S1_OVERSHOOT_PCT = 25.0   # S1: loosened from the plan's 3 % (Ben, 21 Dec 2026); see M10 doc
S1_SETTLE_S = 1.5
# S1A: gear A has about six times gear C's inertia, so its own limits (Ben, 22 Dec 2026)
S1A_OVERSHOOT_PCT = 30.0
S1A_SETTLE_S = 3.0
OSC_P2P_RPM = 30.0        # S2: "no oscillation" means the last 3 s stay inside this
CYCLE_BAND_RPM = 10.0     # S3: crossings of the setpoint counted outside this band
CHATTER_PER_CHANGE = 1.0  # S6: request sign changes allowed per pedal change
EXIT_MS = 20.0            # S7
STALE_MS = 50.0           # S7: the stale check's own wait, before EXIT_MS
STEP_PCT = 0.5            # S9: largest request step at acceptance, %


class Script:
    """Console lines for one harness run, with the time of each named event."""

    def __init__(self):
        self.lines: list[str] = []
        self.ticks = 0
        self.events: dict[str, float] = {}

    def cmd(self, *lines: str):
        self.lines += lines

    def run(self, seconds: float):
        n = int(round(seconds / TICK_S))
        self.lines.append(f"#run {n}")
        self.ticks += n

    def mark(self, name: str):
        self.events[name] = self.ticks * TICK_S


class Harness:
    def __init__(self, zdir: Path, out: Path, gains: dict[str, float], light: str = LIGHT,
                 log=print, impl_j: float = PTO_IMPL_J, sim: dict | None = None):
        self.sim = sim or {}  # simulator parameters set after every preset, e.g. backlash
        self.impl_j = impl_j  # implement inertia at the motor, S3, S5 and S10
        self.pto_j = PTO_GEAR_J + impl_j
        self.pto_sim = ("set noise 0", f"set J {self.pto_j:g}")
        self.light = light  # plant for S1 and S2
        self.exe = silport.build(zdir, log)
        self.commit = silport.zombie_commit(zdir)
        self.out = out
        self.gains = gains
        self.params = {**zombie_param_defaults(zdir), "spdmax": SPDMAX, **gains}

    def ped(self, rpm: float) -> str:
        """The pedal for a setpoint of rpm. The tests keep the plan's shaft
        speeds (written for spdmax 3000), whatever spdmax is."""
        return f"{100.0 * rpm / self.params['spdmax']:.4f}"

    def zp(self, name: str) -> float:
        """A speed-mode parameter as the tests set it."""
        return self.params[name]

    def setup(self, sc: Script, preset: str, throtmode: int = 1, sim=(), zombie=()):
        sc.cmd(f"preset {preset}", "zset GovLog 1", "pedal 0", "canlog 1",
               f"zparam throtmode {throtmode}", f"zparam regenmax {REGENMAX:g}",
               f"zparam regenrpm {REGENRPM:g}", f"zparam regenendrpm {REGENENDRPM:g}",
               f"zparam spdmax {self.params['spdmax']:g}")
        for k, v in self.gains.items():
            sc.cmd(f"zparam {k} {v:g}")
        sc.cmd(*sim, *(f"set {k} {v:g}" for k, v in self.sim.items()), *zombie)
        sc.run(0.1)  # a tick at standstill with the pedal at 0 applies throtmode

    def run(self, name: str, sc: Script) -> loglib.Log:
        r = subprocess.run([str(self.exe), "--zombie-commit", self.commit],
                           input="\n".join(sc.lines) + "\n", capture_output=True, text=True)
        if r.returncode != 0:
            raise silport.SilError(f"{name}: harness exited {r.returncode}: {r.stderr[-500:]}")
        blocks = r.stdout.split("#end\n")
        if "speedmode=1" not in blocks[0]:
            raise silport.SilError("this Zombie tree has no speed mode (src/speedmode.cpp): "
                                   "use --zombie with the speed-mode branch")
        bus = []
        for line, block in zip(sc.lines, blocks[1:]):
            for out in block.splitlines():
                if out.startswith("err"):
                    raise silport.SilError(f"{name}: '{line}' gave '{out}'")
                if out.startswith("("):
                    bus.append(out)
        path = self.out / f"{name}.log"
        path.write_text("\n".join(bus) + "\n")
        return loglib.load(path)


# ---- metrics ------------------------------------------------------------------

def col(log: loglib.Log, name: str) -> np.ndarray:
    return log.grid[name].to_numpy(dtype=float) if name in log.grid.columns \
        else np.full(len(log.grid), np.nan)


def window(log: loglib.Log, t0: float, t1: float) -> np.ndarray:
    t = log.grid.index.to_numpy()
    return (t >= t0 - 1e-9) & (t < t1 - 1e-9)


def settle_time(t, v, target, band, t_from) -> float:
    """Time after t_from until v stays within band of target (nan if never)."""
    m = t >= t_from - 1e-9
    out = np.abs(v[m] - target) > band
    if not out.any():
        return 0.0
    last = np.nonzero(out)[0][-1]
    if last == len(out) - 1:
        return float("nan")
    return float(t[m][last + 1] - t_from)


def crossings(v, target, band) -> int:
    """Crossings of target, counting only excursions beyond band either side."""
    s = np.sign(np.where(np.abs(v - target) > band, v - target, 0.0))
    s = s[s != 0]
    return int(np.sum(s[1:] != s[:-1])) if len(s) > 1 else 0


def sign_changes(v, band) -> int:
    return crossings(v, 0.0, band)


def regen_limit(rpm: np.ndarray) -> np.ndarray:
    """The tapered regen limit, as speed mode and CalcThrottle compute it (%)."""
    rpm = np.abs(rpm)
    lim = np.where(rpm < REGENRPM,
                   (rpm - REGENENDRPM) * REGENMAX / (REGENRPM - REGENENDRPM), REGENMAX)
    return np.where((rpm < 100) | (rpm < REGENENDRPM), 0.0, lim)


def first_after(t, mask, t0) -> float:
    idx = np.nonzero(mask & (t >= t0 - 1e-9))[0]
    return float(t[idx[0]] - t0) if len(idx) else float("nan")


def iae(t, v, target, m) -> float:
    return float(np.nansum(np.abs(v[m] - target[m] if np.ndim(target) else v[m] - target)) * TICK_S)


# ---- tests --------------------------------------------------------------------

def s1(h: Harness, name="S1", rptdelay=0, preset=None, pre=6.0) -> dict:
    sc = Script()
    h.setup(sc, preset or h.light, sim=[f"set rptdelay {rptdelay}", *NOISE_OFF])
    lo_sp, hi_sp = 600.0, 900.0  # the plan's pedal 20 % -> 30 % at spdmax 3000
    sc.cmd(f"pedal {h.ped(lo_sp)}")
    sc.run(pre)
    sc.mark("step")
    sc.cmd(f"pedal {h.ped(hi_sp)}")
    sc.run(5)
    log = h.run(name, sc)
    t, v = log.grid.index.to_numpy(), col(log, SPEED)
    ramp_end = sc.events["step"] + (hi_sp - lo_sp) / float(h.zp("spdrampup"))
    after = window(log, sc.events["step"], t[-1] + 1)
    over = float(np.nanmax(v[after]) - hi_sp)
    settle = settle_time(t, v, hi_sp, 25, ramp_end)
    pre = window(log, sc.events["step"] - 1, sc.events["step"])
    m = {"start_err_rpm": float(np.nanmean(v[pre]) - lo_sp), "overshoot_rpm": over,
         "overshoot_pct": 100 * over / (hi_sp - lo_sp), "settle_s": settle,
         "iae_rpm_s": iae(t, v, hi_sp, after & (t >= ramp_end)),
         "sign_changes": sign_changes(col(log, POTNOM)[after], 0.5)}
    m["pass"] = m["overshoot_pct"] <= S1_OVERSHOOT_PCT and np.isfinite(settle) and settle <= S1_SETTLE_S
    return m


def s1a(h: Harness) -> dict:
    """S1 on the heaviest gear: the slow, overshooting end of the gain range."""
    m = s1(h, name="S1A", preset=HEAVY, pre=15.0)  # J 3.5 takes longer to settle at 600
    m["case"] = f"S1 on {HEAVY}"
    m["pass"] = m["overshoot_pct"] <= S1A_OVERSHOOT_PCT and m["settle_s"] <= S1A_SETTLE_S  # nan fails
    return m


def s2(h: Harness) -> dict:
    sc = Script()
    h.setup(sc, h.light, sim=NOISE_OFF)
    sc.run(1)
    sc.mark("ramp")
    sc.cmd("pedal ramp 0 100 5000")  # the whole range, up to spdmax
    sc.run(5)
    sc.mark("end")
    sc.run(4)
    log = h.run("S2", sc)
    t, v, sp = log.grid.index.to_numpy(), col(log, SPEED), col(log, SP)
    ramp = window(log, sc.events["ramp"], sc.events["end"])
    tail = window(log, sc.events["end"] + 1, t[-1] + 1)
    err = np.abs(v - sp)
    m = {"track_err_max_rpm": float(np.nanmax(err[ramp])),
         "track_err_mean_rpm": float(np.nanmean(err[ramp])),
         "final_sp_rpm": float(np.nanmean(sp[tail])), "final_rpm": float(np.nanmean(v[tail])),
         "osc_p2p_rpm": float(np.nanmax(v[tail]) - np.nanmin(v[tail])),
         "iae_rpm_s": iae(t, v, sp, ramp)}
    m["pass"] = m["track_err_max_rpm"] <= 100 and m["osc_p2p_rpm"] <= OSC_P2P_RPM
    return m


def s3(h: Harness, name="S3", rptdelay=0) -> dict:
    # PTO engagement in gear C: pto_step's 60 Nm over 500 ms, with the
    # implement's inertia (h.impl_j) added at its end, once the speed has
    # settled. Before: J 0.56 (gear C); after: h.pto_j.
    sc = Script()
    h.setup(sc, PTO_PLANT, sim=[f"set rptdelay {rptdelay}", *NOISE_OFF])
    sp = 1500.0
    sc.cmd(f"pedal {h.ped(sp)}")
    sc.run(8)
    sc.mark("load")
    sc.cmd(f"load step 60 500 {h.impl_j:g}")
    sc.run(6)
    log = h.run(name, sc)
    t, v = log.grid.index.to_numpy(), col(log, SPEED)
    t_load = sc.events["load"]
    after = window(log, t_load, t[-1] + 1)
    i_min = np.nanargmin(np.where(after, v, np.inf))
    m = {"sag_rpm": float(sp - v[i_min]), "t_min_s": float(t[i_min] - t_load),
         "recovery_s": settle_time(t, v, sp, 25, t_load + 0.5),
         "cycles": crossings(v[after & (t >= t[i_min])], sp, CYCLE_BAND_RPM) / 2.0,
         "iae_rpm_s": iae(t, v, sp, after),
         "peak_torque_nm": float(np.nanmax(col(log, TMOTOR)[after]))}
    m["pass"] = (m["sag_rpm"] <= 150 and np.isfinite(m["recovery_s"]) and m["recovery_s"] <= 1.0
                 and m["cycles"] <= 2)
    return m


def s4(h: Harness) -> dict:
    sc = Script()
    h.setup(sc, "default")
    sp = 1200.0
    sc.cmd(f"pedal {h.ped(sp)}")
    sc.run(6)
    sc.mark("overrun")
    sc.cmd("load grad -40")
    sc.run(8)
    log = h.run("S4", sc)
    t, v = log.grid.index.to_numpy(), col(log, SPEED)
    hold = window(log, sc.events["overrun"] + 2, t[-1] + 1)
    after = window(log, sc.events["overrun"], t[-1] + 1)
    req = col(log, POTNOM)
    margin = req - regen_limit(col(log, loglib.SPEED))
    m = {"hold_err_max_rpm": float(np.nanmax(np.abs(v[hold] - sp))),
         "peak_err_rpm": float(np.nanmax(np.abs(v[after] - sp))),
         "mean_req_pct": float(np.nanmean(req[hold])),
         "min_regen_margin_pct": float(np.nanmin(margin[after]))}
    m["pass"] = m["hold_err_max_rpm"] <= 50 and m["min_regen_margin_pct"] >= -0.05
    return m


def s5(h: Harness) -> dict:
    # The inverter heat sink over tmphsmax (85 degC default) derates the request
    # through Throttle::TemperatureDerate for 5 s. Friction only: a grade load
    # would roll the shaft backwards while the derate holds zero torque. On the
    # PTO plant: gear C's 22 Nm road load is the friction.
    sc = Script()
    h.setup(sc, PTO_PLANT, sim=h.pto_sim)
    sp = 1500.0
    sc.cmd(f"pedal {h.ped(sp)}")
    sc.run(6)
    sc.mark("hot")
    sc.cmd("set inv_c 90")
    sc.run(5)
    sc.mark("cool")
    sc.cmd("set inv_c 40")
    sc.run(6)
    log = h.run("S5", sc)
    t, v = log.grid.index.to_numpy(), col(log, SPEED)
    hot = window(log, sc.events["hot"] + 0.3, sc.events["cool"])
    after = window(log, sc.events["cool"], t[-1] + 1)
    wind = col(log, WINDUP)
    m = {"derated_min_rpm": float(np.nanmin(v[hot])),
         "derated_mean_req_pct": float(np.nanmean(col(log, POTNOM)[hot])),
         "windup_flag_frac": float(np.nanmean(wind[hot] > 0)),
         "overshoot_rpm": float(np.nanmax(v[after]) - sp),
         "recovery_s": settle_time(t, v, sp, 25, sc.events["cool"])}
    m["overshoot_pct"] = 100 * m["overshoot_rpm"] / sp
    m["pass"] = (m["overshoot_pct"] <= 5 and m["windup_flag_frac"] >= 0.9
                 and np.isfinite(m["recovery_s"]))
    return m


def s6(h: Harness) -> dict:
    sc = Script()
    h.setup(sc, h.light, sim=NOISE_OFF)  # the lightest gear (Ben: tune for the gears)
    sc.cmd(f"pedal {h.ped(1500)}")
    sc.run(6)
    sc.mark("lift")
    sc.cmd("pedal 0")
    sc.run(4)
    sc.mark("low")
    n_changes = 12
    for i in range(n_changes):
        sc.cmd(f"pedal {h.ped(60 if i % 2 == 0 else 120)}")  # 2 <-> 4 % at spdmax 3000
        sc.run(0.5)
    sc.mark("end")
    log = h.run("S6", sc)
    t = log.grid.index.to_numpy()
    req = col(log, POTNOM)
    lift = window(log, sc.events["lift"], sc.events["low"])
    low = window(log, sc.events["low"] + 0.5, sc.events["end"])
    fade = col(log, FADE)
    m = {"lift_sign_changes": sign_changes(req[lift], 0.5),
         "faded": bool(np.nanmax(fade[lift]) > 0),
         "low_sign_changes": sign_changes(req[low], 0.5),
         "low_req_tick_rms_pct": float(np.sqrt(np.nanmean(np.diff(req[low]) ** 2))),
         "low_mean_rpm": float(np.nanmean(col(log, SPEED)[low]))}
    m["pass"] = (m["lift_sign_changes"] <= 1 and m["faded"]
                 and m["low_sign_changes"] <= CHATTER_PER_CHANGE * (n_changes - 1))
    return m


S7_CASES = {  # name: (command on, command off, exit code, extra wait before zero)
    "brake": ("brake on", "brake off", 1, 0.0),
    "pedal_fault": ("pedal fault", "pedal ok", 2, 0.0),
    "stale": ("drop1da on", "drop1da off", 5, STALE_MS),
    "dir_change": ("dir -1", None, 4, 0.0),
}


def s7(h: Harness) -> list[dict]:
    rows = []
    for case, (on, off, code, wait_ms) in S7_CASES.items():
        sc = Script()
        h.setup(sc, "default")
        sc.cmd(f"pedal {h.ped(1500)}")
        sc.run(6)
        sc.mark("exit")
        sc.cmd(on)
        sc.run(1)
        if off:
            sc.cmd(off)
        sc.run(1)
        log = h.run(f"S7_{case}", sc)
        t = log.grid.index.to_numpy()
        te = sc.events["exit"]
        req, integ, ex = col(log, POTNOM), col(log, SPDINT), col(log, EXIT)
        ok_req = req <= 0.05 if case == "brake" else np.abs(req) <= 0.05
        zero_ms = 1000 * first_after(t, ok_req, te)
        held = window(log, te + (wait_ms + 50) / 1000, te + 1)
        m = {"case": case, "zero_ms": zero_ms,
             "held_zero": bool(np.all(ok_req[held])),
             "int_reset_ms": 1000 * first_after(t, np.abs(integ) < 0.005, te),
             "exit_logged": bool(np.any(ex[window(log, te, te + 1)] == code))}
        m["pass"] = (np.isfinite(zero_ms) and zero_ms <= wait_ms + EXIT_MS and m["held_zero"]
                     and m["exit_logged"] and m["int_reset_ms"] <= wait_ms + EXIT_MS)
        rows.append(m)
    return rows


def s8(h: Harness) -> list[dict]:
    rows = []
    for d in (20, 40):
        for fn, tag in ((s1, "S1"), (s3, "S3")):
            m = fn(h, name=f"S8_{tag}_{d}ms", rptdelay=d)
            m["case"] = f"{tag} at rptdelay {d}"
            # S1 at 20 ms fails at every setting that passes S3 (M10 doc), so
            # Ben made it a recorded margin, like 40 ms (21 Dec 2026)
            m["recorded_only"] = d == 40 or tag == "S1"
            rows.append(m)
    return rows


def s9(h: Harness) -> dict:
    sc = Script()
    h.setup(sc, "noload", throtmode=0)
    # Torque mode: 1.9 % of the 0x1D4 full scale (2047 x 0.25 = 512 Nm) is
    # 9.7 Nm, which holds about 1000 rpm on noload.
    sc.cmd("pedal 1.9")
    sc.run(6)
    sc.mark("ask")
    sc.cmd("zparam throtmode 1")
    sc.run(2)
    sc.mark("release")
    sc.cmd("pedal 0")
    sc.run(4)
    sc.mark("drive")
    sc.cmd(f"pedal {h.ped(600)}")
    sc.run(4)
    log = h.run("S9", sc)
    t, v = log.grid.index.to_numpy(), col(log, SPEED)
    req, held, applied = col(log, POTNOM), col(log, HELD), col(log, APPLIED)
    asked = window(log, sc.events["ask"] + 0.2, sc.events["release"])
    a = np.nonzero((applied == 1) & (t >= sc.events["release"]))[0]
    t_acc = float(t[a[0]]) if len(a) else float("nan")
    step = float(np.nanmax(np.abs(np.diff(req[(t >= t_acc - 0.2) & (t <= t_acc + 0.2)])))) \
        if len(a) else float("nan")
    drive = window(log, sc.events["drive"] + 3, t[-1] + 1)
    m = {"rpm_when_asked": float(np.nanmean(v[window(log, sc.events['ask'] - 0.5, sc.events['ask'])])),
         "refused": bool(np.all(applied[asked] == 0)), "flagged": bool(np.all(held[asked] == 1)),
         "accepted_rpm": float(np.abs(v[a[0]])) if len(a) else float("nan"),
         "accept_step_pct": step, "speed_mode_rpm": float(np.nanmean(v[drive]))}
    m["pass"] = (m["refused"] and m["flagged"] and np.isfinite(t_acc) and m["accepted_rpm"] < 50
                 and step <= STEP_PCT)
    return m


def s10(h: Harness) -> list[dict]:
    rows = {}
    for mode in (0, 1):
        sc = Script()
        # baler's plunger pulses (150 Nm, 700 ms, 40 %) on the PTO plant
        h.setup(sc, PTO_PLANT, throtmode=mode, sim=[*h.pto_sim, "load pulse 150 700 40"])
        sc.cmd("pedal 100")
        sc.run(8)
        sc.mark("measure")
        sc.run(10)
        log = h.run(f"S10_{'torque' if mode == 0 else 'speed'}", sc)
        t, v = log.grid.index.to_numpy(), col(log, SPEED)
        m = window(log, sc.events["measure"], t[-1] + 1)
        from sweep import _stroke_p2p  # noqa: E402 (sweep pulls in serial only lazily)
        rows[mode] = {"case": "torque mode + governor" if mode == 0 else "speed mode",
                      "ripple_rpm": _stroke_p2p(t[m], v[m], 0.7),
                      "mean_rpm": float(np.nanmean(v[m])),
                      "peak_torque_nm": float(np.nanmax(col(log, TMOTOR)[m])),
                      "req_tick_rms_pct": float(np.sqrt(np.nanmean(np.diff(col(log, POTNOM)[m]) ** 2)))}
    ok = (rows[1]["ripple_rpm"] < rows[0]["ripple_rpm"]
          and rows[1]["peak_torque_nm"] <= S10_PEAK_NM)
    rows[1]["pass"] = ok
    rows[0]["pass"] = ok
    return [rows[0], rows[1]]


def s11(h: Harness) -> dict:
    """Recorded only: the road oscillation through the speed loop, 1500 rpm
    held on the light gear with its fitted road noise on (M5e). The governor
    at shift 4 passed little of it; a fast speed filter passes more."""
    sc = Script()
    h.setup(sc, h.light)
    sc.cmd(f"pedal {h.ped(1500)}")
    sc.run(8)
    sc.mark("hold")
    sc.run(10)
    log = h.run("S11", sc)
    hold = window(log, sc.events["hold"], 1e9)
    v, req = col(log, SPEED)[hold], col(log, POTNOM)[hold]
    rms = float(np.sqrt(np.nanmean(np.diff(req) ** 2)))
    return {"case": f"road noise on {h.light}", "shaft_p2p_rpm": float(np.nanmax(v) - np.nanmin(v)),
            "req_tick_rms_pct": rms, "req_tick_rms_nm": rms * 5.12,
            "req_p2p_nm": float(np.nanmax(req) - np.nanmin(req)) * 5.12,
            "pass": True, "recorded_only": True}


TESTS = {"S1": s1, "S1A": s1a, "S2": s2, "S3": s3, "S4": s4, "S5": s5, "S6": s6, "S7": s7,
         "S8": s8, "S9": s9, "S10": s10, "S11": s11}


# ---- driver -------------------------------------------------------------------

def zombie_param_defaults(zdir: Path) -> dict[str, float]:
    """Speed-mode parameter defaults from the tree's include/param_prj.h."""
    out = {}
    for line in (zdir / "include" / "param_prj.h").read_text(errors="replace").splitlines():
        if "CAT_SPEEDMODE" in line and "PARAM_ENTRY" in line:
            parts = [p.strip() for p in line.split("(", 1)[1].split(")")[0].split(",")]
            out[parts[1]] = float(parts[5])
    return out


def fmt(v) -> str:
    if isinstance(v, (bool, np.bool_)):
        return "yes" if v else "no"
    if isinstance(v, float):
        return "nan" if not np.isfinite(v) else f"{v:.3g}" if abs(v) < 100 else f"{v:.0f}"
    return str(v)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--zombie", help="Stm32-vcu tree on branch speed-mode (default ZOMBIE_DIR or ../Stm32-vcu)")
    ap.add_argument("--out", help="results folder (default docs/bench/results/<date>_speed_harness)")
    ap.add_argument("--only", help="comma-separated tests, e.g. S1,S3")
    ap.add_argument("--light", default=LIGHT,
                    help=f"preset for S1, S2 and S11 (default {LIGHT}, the lightest measured gear; "
                         f"S1A always runs on {HEAVY})")
    ap.add_argument("--impl-j", type=float, default=PTO_IMPL_J, metavar="KGM2",
                    help="implement inertia at the motor for S3, S5 and S10: J at the PTO shaft "
                         f"/ 11.1 (default {PTO_IMPL_J:g}, a placeholder)")
    ap.add_argument("--sim", action="append", default=[], metavar="NAME=VALUE",
                    help="simulator parameter for every test, e.g. backlash=10, kshaft=100 (repeatable)")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="speed-mode parameter for every test, e.g. spdkp=3 (repeatable)")
    a = ap.parse_args(argv)
    try:
        zdir = silport.zombie_dir(a.zombie)
    except silport.SilError as e:
        print(e, file=sys.stderr)
        return 2
    defaults = zombie_param_defaults(zdir)
    if not defaults:
        print(f"{zdir} has no speed-mode parameters: use the speed-mode branch", file=sys.stderr)
        return 2
    gains = {}
    for s in a.set:
        k, _, v = s.partition("=")
        if k not in defaults:
            print(f"--set {s}: not a speed-mode parameter ({', '.join(defaults)})", file=sys.stderr)
            return 2
        gains[k] = float(v)
    sim = {k: float(v) for k, _, v in (s.partition("=") for s in a.sim)}
    out = Path(a.out) if a.out else ROOT / "docs/bench/results" / f"{dt.date.today()}_speed_harness"
    out.mkdir(parents=True, exist_ok=True)
    try:
        h = Harness(zdir, out, gains, a.light, impl_j=a.impl_j, sim=sim)
    except silport.SilError as e:
        print(e, file=sys.stderr)
        return 2
    params = h.params

    names = [n.strip().upper() for n in a.only.split(",")] if a.only else list(TESTS)
    rows = []
    for n in names:
        if n not in TESTS:
            print(f"unknown test {n}", file=sys.stderr)
            return 2
        try:
            res = TESTS[n](h)
        except silport.SilError as e:
            print(e, file=sys.stderr)
            return 1
        for r in res if isinstance(res, list) else [res]:
            r = {"test": n, **r}
            rows.append(r)
            extra = ", ".join(f"{k} {fmt(v)}" for k, v in r.items() if k not in ("test", "pass"))
            print(f"{n:4} {'PASS' if r['pass'] else 'FAIL'}  {extra}")

    keys = ["test", "case", "pass"] + sorted({k for r in rows for k in r} - {"test", "case", "pass"})
    with open(out / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: fmt(r[k]) if k in r else "" for k in keys})

    passed = sum(bool(r["pass"]) for r in rows if not r.get("recorded_only"))
    counted = sum(1 for r in rows if not r.get("recorded_only"))
    lines = [f"# Speed-mode tests in the harness, {dt.date.today()}", "",
             f"Zombie {h.commit} ({zdir.name}). Speed-mode parameters: "
             + ", ".join(f"`{k}` {v:g}" for k, v in params.items() if k != "throtmode")
             + " (each test sets `throtmode` itself).",
             f"S1, S2, S6 and S11 on `{h.light}`, S1A on `{HEAVY}`; S3, S5 and S10 on the PTO plant (`{PTO_PLANT}`, J {h.pto_j:g}: gear C plus an assumed {h.impl_j:g} kg m2 implement); all but S11 with the road noise off. Tractor governor setup otherwise (revlim 2200, govKp 11, shift 4, regenmax {REGENMAX:g}).", "",
             f"{passed} of {counted} rows pass (recorded only: S8's S1 at 20 ms and both at 40 ms, and S11).", "",
             "| Test | Case | Result | Metrics | Criterion |", "| --- | --- | --- | --- | --- |"]
    for r in rows:
        res = "recorded" if r.get("recorded_only") else ("pass" if r["pass"] else "**fail**")
        met = ", ".join(f"{k} {fmt(v)}" for k, v in r.items()
                        if k not in ("test", "case", "pass", "recorded_only"))
        lines.append(f"| {r['test']} | {r.get('case', '')} | {res} | {met} | {CRITERIA[r['test']]} |")
    lines += ["", f"Simulator overrides: {h.sim or 'none (rigid driveline, no backlash)'}. "
              "Not covered in the harness yet (plan M11): a two-channel pedal, "
              "the pedal on the Zombie's analogue input."]
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    print(f"\n{passed}/{counted} pass; results in {out}")
    return 0 if passed == counted else 1


if __name__ == "__main__":
    sys.exit(main())
