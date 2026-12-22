"""Sweep driveline backlash against the speed-mode gains (M11).

Runs the tests that backlash can upset (S1, S1A, S2 to S6, S10 and the
recorded S11) at each gap, for the best-fit shaft and the two worst shafts the
22 Nov road log still allows, and writes results.csv. About half a minute.

  python tools/speed_backlash.py --zombie ../Stm32-vcu-speed-mode --out <folder>
"""
from __future__ import annotations

import argparse
import csv
import itertools
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import silport  # noqa: E402
import speed_tests as st  # noqa: E402

GAPS = (0, 3, 5, 7, 10, 20)  # degrees at the motor shaft; 0 = rigid. The log rules out more
SHAFTS = ((1200, 0.3), (600, 0.2), (300, 0.4))  # Nm/rad, damping ratio
GAINS = ((14, 18), (12, 14), (10, 14), (7, 10))  # spdkp, spdki at spdflt 0


def one(job) -> dict:
    zdir, gap, (k, zeta), (kp, ki), extra, impl_j = job
    with tempfile.TemporaryDirectory() as tmp:
        h = st.Harness(zdir, Path(tmp), {"spdflt": 0, "spdkp": kp, "spdki": ki, **extra},
                       log=lambda *_: None, impl_j=impl_j,
                       sim={"backlash": gap, "kshaft": k, "zshaft": zeta})
        r = {n: st.TESTS[n](h) for n in ("S1", "S1A", "S2", "S3", "S4", "S5", "S6", "S11")}
        r["S10"] = st.s10(h)[1]
        r["S3_40"] = st.s3(h, "S3_40", 40)
    fails = [n for n in ("S1", "S1A", "S2", "S3", "S4", "S5", "S6", "S10") if not r[n]["pass"]]
    return {**extra, "impl_j": impl_j, "gap_deg": gap, "kshaft": k, "zshaft": zeta, "kp": kp, "ki": ki, "fails": " ".join(fails),
            "s1_ov": r["S1"]["overshoot_pct"], "s1_settle": r["S1"]["settle_s"],
            "s1a_ov": r["S1A"]["overshoot_pct"], "s1a_settle": r["S1A"]["settle_s"],
            "s2_osc": r["S2"]["osc_p2p_rpm"], "s3_sag": r["S3"]["sag_rpm"],
            "s3_rec": r["S3"]["recovery_s"], "s3_40_sag": r["S3_40"]["sag_rpm"],
            "s5_ov": r["S5"]["overshoot_pct"], "s6_lift": r["S6"]["lift_sign_changes"],
            "s6_low": r["S6"]["low_sign_changes"], "s6_jitter_pct": r["S6"]["low_req_tick_rms_pct"],
            "s10_ripple": r["S10"]["ripple_rpm"], "s10_peak": r["S10"]["peak_torque_nm"],
            "s11_nm": r["S11"]["req_tick_rms_nm"], "s11_p2p": r["S11"]["shaft_p2p_rpm"]}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--zombie", help="Stm32-vcu tree on branch speed-mode")
    ap.add_argument("--out", required=True, help="results folder")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="speed-mode parameter for every run, e.g. spdease=2 (repeatable)")
    ap.add_argument("--impl-j", type=float, default=st.PTO_IMPL_J, help="as speed_tests.py")
    ap.add_argument("--jobs", type=int, default=9)
    a = ap.parse_args()
    zdir = silport.zombie_dir(a.zombie)
    silport.build(zdir, print)  # once, before the workers share it
    extra = {k: float(v) for k, _, v in (s.partition("=") for s in a.set)}
    jobs = [(zdir, *x, extra, a.impl_j) for x in itertools.product(GAPS, SHAFTS, GAINS)
            if x[0] or x[1] == SHAFTS[0]]  # the shaft does nothing when rigid
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(one, jobs))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} rows in {out / 'results.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
