"""Sweep the PTO implement's inertia against the speed-mode gains (M10).

Runs S3 (also at rptdelay 20 and 40), S5 and S10 of speed_tests.py, the tests on
the PTO plant, for every inertia and gain pair, and writes results.csv. About
40 s on 9 processes.

  python tools/speed_inertia.py --zombie ../Stm32-vcu-speed-mode --out <folder>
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

IMPL_J = (0, 0.3, 0.6, 1, 1.5, 2, 3)  # kg m2 at the motor; x 11.1 at the PTO shaft
KP = (7, 10, 12, 14, 16, 18, 22)
KI = (10, 14, 18, 24)
FLT = 0


def one(job) -> dict:
    zdir, j, kp, ki = job
    with tempfile.TemporaryDirectory() as tmp:
        h = st.Harness(zdir, Path(tmp), {"spdflt": FLT, "spdkp": kp, "spdki": ki},
                       log=lambda *_: None, impl_j=j)
        s3, s20, s40 = st.s3(h), st.s3(h, "S3_20", 20), st.s3(h, "S3_40", 40)
        s5 = st.s5(h)
        torque, speed = st.s10(h)
    return {"impl_j": j, "f": FLT, "kp": kp, "ki": ki,
            "s3": s3["pass"], "sag": s3["sag_rpm"], "rec": s3["recovery_s"],
            "s20": s20["pass"], "rec20": s20["recovery_s"],
            "s40": s40["pass"], "sag40": s40["sag_rpm"],
            "s5": s5["pass"], "s5ov": s5["overshoot_pct"], "s5rec": s5["recovery_s"],
            "s10": speed["pass"], "rip": speed["ripple_rpm"], "ripT": torque["ripple_rpm"],
            "pk": speed["peak_torque_nm"], "pkT": torque["peak_torque_nm"]}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--zombie", help="Stm32-vcu tree on branch speed-mode")
    ap.add_argument("--out", required=True, help="results folder")
    ap.add_argument("--jobs", type=int, default=9)
    a = ap.parse_args()
    zdir = silport.zombie_dir(a.zombie)
    silport.build(zdir, print)  # once, before the workers share it
    jobs = [(zdir, *x) for x in itertools.product(IMPL_J, KP, KI)]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(one, jobs, chunksize=2))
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
