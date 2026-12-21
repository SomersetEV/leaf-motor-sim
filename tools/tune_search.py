"""Gain search over the software-in-the-loop harness (plan section 16, M5d).

Searches the Zombie governor's gains (govKp, govKi, govKd, govFlt, govImax)
for one setting that serves every scenario in a search spec, in three stages:

1. Grid. Every candidate of the spec's grid runs every scenario. Limit
   scenarios run at each robustness corner (J scaled, torque lag tau and
   extra report delay rptdelay changed) and must stay inside the hard limits:
   the ring after a load step decays below `ring_decay` per cycle, the speed
   after the step stays within `tail_over_rpm` of revlim, and the no-load
   speed before it settles within `noload_p2p_rpm` peak to peak. (Any govKi
   above 0 fails the first: the integral unwinding after the step makes the
   relay at revlim, M5c finding 3.) Cost scenarios run at the
   nominal corner and give metrics.cost() with the scenario's weights.
2. Refinement. From the best feasible grid points, scipy's Nelder-Mead over
   govKp, govKi and govKd (govFlt and govImax held), on cost plus a penalty
   for each limit exceeded, with gains rounded to the spec's steps.
3. Final check. The top candidates and the tractor's own setting run the
   limit scenarios over the whole robustness box, and the report scenarios
   (placeholder presets and the neutral shaft) at nominal.

Every case is one set of sweep.run_set in a fresh harness process (so a
result never depends on what ran before it), with the harness advancing in
whole steps (SilPort.fast). Cases run in parallel, one process per core.

Output, in --out: grid.csv (every grid candidate: feasible, cost, per
scenario cost and the worst limit values), refine.csv, final.csv (the top
candidates over the box), cases.csv (every case's metrics), summary.md, and
one sweep YAML per scenario with the tractor's setting and the top three
(bench_<scenario>.yaml), for confirming the ranking on the bench with sweep.py.

    python tune_search.py scripts/search_m5d.yaml --out <folder> [--jobs 10]
    python tune_search.py scripts/search_m5d.yaml --rank road_a=<folder> road_b=<folder> ...

--rank scores bench (or harness) results of the bench YAMLs with the spec's
cost, and prints the ranking next to the search's own (acceptance of M5d).
"""

from __future__ import annotations

import argparse
import csv
import itertools
import math
import os
import shutil
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

import metrics as mt

GAINS = ("govKp", "govKi", "govKd", "govFlt", "govImax")
LIMIT_KEYS = ("ring_decay", "tail_over_rpm", "noload_p2p_rpm")
ROLES = ("limit", "cost", "report")
COST_WEIGHT_SETS = {"default": None, "road": mt.ROAD_COST_WEIGHTS}
PENALTY = 1000.0  # cost added per unit of relative excess over a limit, in refinement


class SearchError(Exception):
    pass


# --- Spec -------------------------------------------------------------------

def load_spec(text: str) -> dict:
    s = yaml.safe_load(text) or {}
    for k in ("grid", "corners", "limits", "scenarios"):
        if not s.get(k):
            raise SearchError(f"spec needs '{k}'")
    bad = [k for k in s["grid"] if k not in GAINS]
    if bad:
        raise SearchError(f"grid: not a governor gain: {', '.join(bad)}")
    if "nominal" not in s["corners"]:
        raise SearchError("corners needs 'nominal'")
    bad = [k for k in s["limits"] if k not in LIMIT_KEYS]
    if bad:
        raise SearchError(f"limits: unknown: {', '.join(bad)}")
    for name, sc in s["scenarios"].items():
        if sc.get("role") not in ROLES:
            raise SearchError(f"scenario {name}: role must be one of {ROLES}")
        if not (("preset" in (sc.get("load") or {})) ^ ("profile" in (sc.get("load") or {}))):
            raise SearchError(f"scenario {name}: load needs exactly one of 'preset' or 'profile'")
        for c in sc.get("corners", ["nominal"]):
            if c not in s["corners"]:
                raise SearchError(f"scenario {name}: unknown corner {c}")
        if any("J" in s["corners"][c] for c in sc.get("corners", ["nominal"])) and "J" not in sc:
            raise SearchError(f"scenario {name}: a corner scales J, so the scenario needs its nominal J")
        if sc.get("cost_weights", "default") not in COST_WEIGHT_SETS and not isinstance(sc.get("cost_weights"), dict):
            raise SearchError(f"scenario {name}: cost_weights must be one of {list(COST_WEIGHT_SETS)} or a dict")
    if not any(sc["role"] == "cost" for sc in s["scenarios"].values()):
        raise SearchError("spec needs at least one cost scenario")
    s.setdefault("revlim", 2200)
    s.setdefault("imax_when_ki0", 100)
    s.setdefault("reference", {"govKp": 11, "govKi": 0, "govKd": 0, "govFlt": 4, "govImax": 100})
    s.setdefault("refine", {})
    return s


def candidates(spec: dict) -> list[dict]:
    """The grid as gain dicts. govImax only matters with govKi above 0, so a
    candidate with govKi 0 is tried once, at imax_when_ki0."""
    g = spec["grid"]
    axes = [list(g.get(k, [spec["reference"][k]])) for k in GAINS]
    seen, out = set(), []
    for vals in itertools.product(*axes):
        c = dict(zip(GAINS, (float(v) for v in vals)))
        if c["govKi"] == 0:
            c["govImax"] = float(spec["imax_when_ki0"])
        k = key(c)
        if k not in seen:
            seen.add(k)
            out.append(c)
    return out


def key(c: dict) -> tuple:
    return tuple(round(float(c[k]), 4) for k in GAINS)


def label(c: dict) -> str:
    s = f"Kp {c['govKp']:g} Ki {c['govKi']:g} Kd {c['govKd']:g} flt {c['govFlt']:g}"
    return s + (f" Imax {c['govImax']:g}" if c["govKi"] > 0 else "")


def case_sim(sc: dict, corner: dict) -> dict:
    """The simulator parameters of one case: the scenario's, then the corner's,
    with J as a multiple of the scenario's nominal J. J is always set when the
    scenario has one, so the no-load phase (after preset default) has it too."""
    sim = dict(sc.get("sim") or {})
    if "J" in sc and "J" not in corner:
        sim["J"] = float(sc["J"])
    for k, v in corner.items():
        sim[k] = round(float(v) * float(sc["J"]), 5) if k == "J" else v
    return sim


# --- One case in the harness ------------------------------------------------

def _quiet(*a, **k):
    pass


def run_case(task: tuple) -> dict:
    """Runs one (candidate, scenario, corner) in a fresh harness and returns
    sweep.score()'s metrics. task = (gains, scenario name, scenario, corner
    name, corner, revlim, zombie dir, folder to keep the bus log in or None)."""
    import sweep
    from silport import SilPort

    gains, sname, sc, cname, corner, revlim, zdir, keep = task
    sim = case_sim(sc, corner)
    tmp = Path(tempfile.mkdtemp(prefix="m5d_"))
    try:
        with SilPort(zdir, log=_quiet) as p:
            p.fast = True
            con = sweep.Console(p, log=_quiet, clock=p.clock, sleep=p.sleep)
            con.cmd("stream 0")
            con.cmd("canlog 0")
            names = sorted(set(GAINS) | {"revlim"})
            g = {**gains, "revlim": revlim}
            con.cmd("zset GovLog 1")
            # The harness Zombie starts at its compiled defaults (govKp 30,
            # govKi 2). Put the candidate in before run_set's clear phase, so
            # the integral it clears is not wound up again at other gains, and
            # a govKi 0 candidate starts with none.
            for n in names:
                con.cmd(f"zset {n} {g[n]}")
            original = dict(g)
            row = sweep.run_set(con, sc["load"], 1, 1, g, sim, original, names, [],
                                float(sc.get("settle_s", 8)), float(sc.get("run_s", 30)),
                                float(sc.get("tail_s", 4)), 1, 1, tmp, _quiet)
        if keep:
            Path(keep).mkdir(parents=True, exist_ok=True)
            shutil.move(str(tmp / "run_01_bus.log"),
                        str(Path(keep) / f"{sname}_{cname}_{label(gains).replace(' ', '_')}_bus.log"))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    row.update({"scenario": sname, "corner": cname, **{f"sim_{k}": v for k, v in sim.items()}})
    return row


class Runner:
    """Runs cases in parallel and caches them by (gains, scenario, corner)."""

    def __init__(self, spec: dict, zdir: str, jobs: int, log=print):
        self.spec = spec
        self.zdir = zdir
        self.pool = ProcessPoolExecutor(max_workers=jobs)
        self.cache: dict[tuple, dict] = {}
        self.log = log
        self.n_run = 0

    def run(self, cases: list[tuple[dict, str, str]], keep: str | None = None) -> None:
        """cases: (gains, scenario, corner). Results go to the cache."""
        todo, seen = [], set()
        for g, s, c in cases:
            k = (key(g), s, c)
            if k not in self.cache and k not in seen:
                seen.add(k)
                todo.append((g, s, c))
        if not todo:
            return
        tasks = [(g, s, self.spec["scenarios"][s], c, self.spec["corners"][c],
                  self.spec["revlim"], self.zdir, keep) for g, s, c in todo]
        t0 = time.time()
        for (g, s, c), row in zip(todo, self.pool.map(run_case, tasks, chunksize=4)):
            self.cache[(key(g), s, c)] = row
        self.n_run += len(todo)
        self.log(f"  {len(todo)} cases in {time.time() - t0:.0f} s")

    def get(self, g: dict, s: str, c: str) -> dict:
        return self.cache[(key(g), s, c)]

    def close(self):
        self.pool.shutdown()


# --- Judging a candidate ----------------------------------------------------

def scenario_cost(sc: dict, m: dict) -> float:
    w = sc.get("cost_weights", "default")
    return mt.cost(m, w if isinstance(w, dict) else COST_WEIGHT_SETS[w])


def limit_values(m: dict) -> dict:
    """The limit metrics of one case. A ring with no peak beyond the
    hysteresis has no decay to judge, so it counts as 0."""
    d = m.get("ring_decay", float("nan"))
    if not np.isfinite(d) and m.get("ring_peaks", 0) == 0:
        d = 0.0
    return {"ring_decay": d, "tail_over_rpm": m.get("tail_over_rpm", float("nan")),
            "noload_p2p_rpm": m.get("noload_p2p_rpm", float("nan"))}


def excess(limits: dict, vals: dict) -> float:
    """Sum of the relative excess over each limit (0 when all are met; a
    missing value counts as a full limit over)."""
    e = 0.0
    for k, lim in limits.items():
        v = vals.get(k, float("nan"))
        if not np.isfinite(v):
            e += 1.0
        elif v > lim:
            e += (v - lim) / max(abs(lim), 1e-6)
    return e


def judge(spec: dict, run: Runner, g: dict, corners_for=None) -> dict:
    """Feasibility, cost and the worst limit values of one candidate, from
    cached cases. corners_for(scenario) gives the corners to judge limits
    over (default: the scenario's own list)."""
    lim = spec["limits"]
    row = {**{k: g[k] for k in GAINS}}
    worst = {k: -math.inf for k in LIMIT_KEYS}
    where = {k: "" for k in LIMIT_KEYS}
    fails, exc = [], 0.0
    total = 0.0
    for sname, sc in spec["scenarios"].items():
        if sc["role"] == "limit":
            for cname in (corners_for(sname) if corners_for else sc.get("corners", ["nominal"])):
                v = limit_values(run.get(g, sname, cname))
                e = excess(lim, v)
                exc += e
                if e > 0:
                    fails.append(f"{sname}/{cname}")
                for k in LIMIT_KEYS:
                    x = v[k] if np.isfinite(v[k]) else math.inf
                    if x > worst[k]:
                        worst[k], where[k] = x, f"{sname}/{cname}"
        elif sc["role"] == "cost":
            c = scenario_cost(sc, run.get(g, sname, "nominal"))
            row[f"cost_{sname}"] = c
            total += float(sc.get("weight", 1.0)) * c
    row["feasible"] = not fails
    row["cost"] = total
    row["excess"] = exc
    for k in LIMIT_KEYS:
        row[f"worst_{k}"] = worst[k]
        row[f"worst_{k}_at"] = where[k]
    row["fails"] = " ".join(fails)
    return row


def limit_cases(spec: dict, g: dict, corners_for=None) -> list:
    out = []
    for sname, sc in spec["scenarios"].items():
        if sc["role"] == "limit":
            for c in (corners_for(sname) if corners_for else sc.get("corners", ["nominal"])):
                out.append((g, sname, c))
    return out


def cost_cases(spec: dict, g: dict) -> list:
    return [(g, s, "nominal") for s, sc in spec["scenarios"].items() if sc["role"] == "cost"]


def rank(rows: list[dict]) -> list[dict]:
    """Feasible first by cost; then the rest by limit excess, then cost."""
    return sorted(rows, key=lambda r: (not r["feasible"], 0 if r["feasible"] else r["excess"],
                                       r["cost"] if np.isfinite(r["cost"]) else math.inf))


# --- Refinement -------------------------------------------------------------

def refine(spec: dict, run: Runner, starts: list[dict], log=print) -> list[dict]:
    """Nelder-Mead from each start over govKp, govKi and govKd, with govFlt
    and govImax held, on cost plus PENALTY per unit of limit excess. Gains
    are rounded to the spec's steps and never go below 0."""
    from scipy.optimize import minimize

    cfg = spec.get("refine") or {}
    steps = {"govKp": 0.25, "govKi": 0.125, "govKd": 0.125, **(cfg.get("steps") or {})}
    var = [k for k in ("govKp", "govKi", "govKd") if k in steps]
    hi = {k: max(spec["grid"].get(k, [spec["reference"][k]])) * 1.5 + steps[k] for k in var}
    rows = []
    for s0 in starts:
        log(f"refining from {label(s0)}")

        def gains_of(x):
            g = dict(s0)
            for k, v in zip(var, x):
                g[k] = float(np.clip(round(v / steps[k]) * steps[k], 0.0, hi[k]))
            if g["govKi"] == 0:
                g["govImax"] = float(spec["imax_when_ki0"])
            elif s0["govKi"] == 0:
                g["govImax"] = float(max(spec["grid"].get("govImax", [100])))
            return g

        def f(x):
            g = gains_of(x)
            run.run(limit_cases(spec, g) + cost_cases(spec, g))
            r = judge(spec, run, g)
            r["start"] = label(s0)
            rows.append(r)
            return r["cost"] + PENALTY * r["excess"]

        x0 = np.array([s0[k] for k in var], dtype=float)
        # A first simplex a few steps wide, so rounding does not flatten it
        simplex = [x0] + [x0 + np.eye(len(var))[i] * max(4 * steps[k], 0.15 * x0[i])
                          for i, k in enumerate(var)]
        minimize(f, x0, method="Nelder-Mead",
                 bounds=[(0.0, hi[k]) for k in var],
                 options={"initial_simplex": np.array(simplex), "maxfev": int(cfg.get("max_evals", 40)),
                          "xatol": min(steps.values()), "fatol": 0.5})
    return rows


DISTINCT_KP = 0.25  # bench candidates of one structure differ by at least this share of govKp


def pick_distinct(rows: list[dict], n: int, taken: list[dict] | None = None) -> list[dict]:
    """The first n rows, in order, that differ from every one already taken in
    govFlt, govKi or govKd, or by DISTINCT_KP in govKp. Neighbours on the grid
    differ by less than the bench repeats (item I5), so ranking them on the
    bench would test nothing."""
    out = list(taken or [])
    for r in rows:
        if len(out) - len(taken or []) >= n:
            break
        g = {k: r[k] for k in GAINS}
        if all(any(g[k] != t[k] for k in ("govFlt", "govKi", "govKd"))
               or abs(g["govKp"] / max(t["govKp"], 1e-6) - 1) >= DISTINCT_KP for t in out):
            out.append(g)
    return out[len(taken or []):]


# --- Output -----------------------------------------------------------------

def write_csv(rows: list[dict], path: Path):
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def bench_yaml(spec: dict, sname: str, sets: list[tuple[str, dict]]) -> str:
    """A sweep.py YAML that runs the scenario, at each of its corners, for
    each named gain set."""
    sc = spec["scenarios"][sname]
    corners = sc.get("corners", ["nominal"])
    lines = [f"# M5d bench confirmation: scenario {sname} ({sc['role']}), from tune_search.py.",
             f"# {sc.get('note', '').strip()}" if sc.get("note") else None,
             "# Sets, in the search's order:"]
    lines += [f"#   {n}: {label(g)}" for n, g in sets]
    lines += [f"#   python sweep.py <this file> --port COM3 --out <folder>",
              "load: " + yaml.safe_dump(sc["load"], default_flow_style=True, sort_keys=False, width=1000).strip(),
              f"settle_s: {sc.get('settle_s', 8)}", f"run_s: {sc.get('run_s', 30)}",
              f"tail_s: {sc.get('tail_s', 4)}",
              f"base: {{revlim: {spec['revlim']}}}", "sets:"]
    for n, g in sets:
        for c in corners:
            gains = {k: (int(v) if float(v).is_integer() else v) for k, v in g.items()}
            sim = {k: (int(v) if isinstance(v, float) and v.is_integer() else v)
                   for k, v in case_sim(sc, spec["corners"][c]).items()}
            body = yaml.safe_dump({**gains, "sim": sim}, default_flow_style=True, sort_keys=False,
                                  width=1000).strip()
            lines.append(f"  - {body}   # {n}" + (f", corner {c}" if len(corners) > 1 else ""))
    return "\n".join(x for x in lines if x is not None) + "\n"


def fmt(v, nd=3):
    if isinstance(v, float):
        if not np.isfinite(v):
            return "-" if np.isnan(v) else "inf"
        return f"{v:.{nd}g}"
    return str(v)


def table(rows: list[dict], cols: list[str], heads: list[str] | None = None) -> str:
    heads = heads or cols
    out = ["| " + " | ".join(heads) + " |", "| " + " | ".join("---" for _ in cols) + " |"]
    for r in rows:
        out.append("| " + " | ".join(fmt(r.get(c, "")) for c in cols) + " |")
    return "\n".join(out)


# --- Main -------------------------------------------------------------------

def search(spec: dict, out: Path, zdir: str, jobs: int, top_n: int = 3, log=print) -> dict:
    run = Runner(spec, zdir, jobs, log)
    try:
        cands = candidates(spec)
        ref = {k: float(v) for k, v in spec["reference"].items()}
        log(f"grid: {len(cands)} candidates")
        run.run([c for g in cands + [ref] for c in limit_cases(spec, g) + cost_cases(spec, g)])
        grid = rank([judge(spec, run, g) for g in cands])
        write_csv(grid, out / "grid.csv")
        feas = [r for r in grid if r["feasible"]]
        log(f"grid: {len(feas)} of {len(grid)} feasible")

        n_start = int((spec.get("refine") or {}).get("top", 3))
        starts, seen_flt = [], set()
        for r in feas:  # the best per govFlt, then the next best
            if r["govFlt"] not in seen_flt:
                seen_flt.add(r["govFlt"])
                starts.append({k: r[k] for k in GAINS})
            if len(starts) == n_start:
                break
        for r in feas:
            if len(starts) >= n_start:
                break
            g = {k: r[k] for k in GAINS}
            if key(g) not in {key(s) for s in starts}:
                starts.append(g)
        ref_rows = refine(spec, run, starts, log) if starts and n_start > 0 else []
        write_csv(ref_rows, out / "refine.csv")

        allrows = {key({k: r[k] for k in GAINS}): r for r in grid + ref_rows}
        ranked = rank(list(allrows.values()))
        top = pick_distinct([r for r in ranked if r["feasible"]], top_n)
        if len(top) < top_n:
            log(f"only {len(top)} distinct feasible candidates; filling with the least infeasible")
            top += pick_distinct([r for r in ranked if not r["feasible"]], top_n - len(top), top)

        # Final: the whole robustness box on the limit scenarios, report scenarios at nominal
        box = spec.get("final_box") or {}
        box_names = []
        if box:
            for vals in itertools.product(*[box[k] for k in box]):
                n = "box_" + "_".join(f"{k}{v:g}" for k, v in zip(box, vals))
                spec["corners"][n] = dict(zip(box, vals))
                box_names.append(n)
        corners_for = (lambda s: box_names) if box_names else None
        finals = top + ([ref] if key(ref) not in {key(t) for t in top} else [])
        cases = []
        for g in finals:
            cases += limit_cases(spec, g, corners_for) + cost_cases(spec, g)
            cases += [(g, s, "nominal") for s, sc in spec["scenarios"].items() if sc["role"] == "report"]
        run.run(cases)
        final = []
        for i, g in enumerate(finals):
            r = judge(spec, run, g, corners_for)
            r["name"] = f"#{i + 1}" if i < len(top) else "tractor today"
            if i < len(top) and key(g) == key(ref):
                r["name"] += " (tractor today)"
            for s, sc in spec["scenarios"].items():
                if sc["role"] == "report":
                    m = run.get(g, s, "nominal")
                    for k in sc.get("report", ["cost"]):
                        r[f"{s}_{k}"] = scenario_cost(sc, m) if k == "cost" else m.get(k, float("nan"))
            final.append(r)
        write_csv(final, out / "final.csv")
        write_csv([dict(r, **{f"gain_{k}": v for k, v in zip(GAINS, kk)})
                   for (kk, _, _), r in run.cache.items()], out / "cases.csv")
        named = [(r["name"], {k: r[k] for k in GAINS}) for r in final]
        for s, sc in spec["scenarios"].items():
            if sc["role"] in ("cost", "limit"):
                (out / f"bench_{s}.yaml").write_text(bench_yaml(spec, s, named))
        write_summary(spec, grid, ref_rows, final, out, run.n_run)
        return {"grid": grid, "refine": ref_rows, "final": final}
    finally:
        run.close()


def write_summary(spec, grid, ref_rows, final, out: Path, n_cases: int):
    cost_s = [s for s, sc in spec["scenarios"].items() if sc["role"] == "cost"]
    rep = [f"{s}_{k}" for s, sc in spec["scenarios"].items() if sc["role"] == "report"
           for k in sc.get("report", ["cost"])]
    feas = [r for r in grid if r["feasible"]]
    lim = spec["limits"]
    lines = ["# M5d gain search", "",
             f"{len(grid)} grid candidates, {len(feas)} feasible; {len(ref_rows)} refinement evaluations; "
             f"{n_cases} harness cases. Limits: " + ", ".join(f"{k} {v}" for k, v in lim.items()) + ".", "",
             "## Final candidates, limits over the whole robustness box", "",
             table(final, ["name", *GAINS, "feasible", "cost", *[f"cost_{s}" for s in cost_s],
                           "worst_ring_decay", "worst_ring_decay_at", "worst_tail_over_rpm",
                           "worst_noload_p2p_rpm", *rep]), "",
             "## Best feasible grid candidates", "",
             table(feas[:15], [*GAINS, "cost", *[f"cost_{s}" for s in cost_s], "worst_ring_decay",
                               "worst_ring_decay_at", "worst_tail_over_rpm", "worst_noload_p2p_rpm"]), "",
             "## Best feasible per govFlt and govKi (grid)", ""]
    best = {}
    for r in feas:
        best.setdefault((r["govFlt"], r["govKi"] > 0), r)
    lines.append(table(sorted(best.values(), key=lambda r: (r["govFlt"], r["govKi"])),
                       [*GAINS, "cost", *[f"cost_{s}" for s in cost_s], "worst_ring_decay"]))
    lines += ["", "## Highest feasible govKp per govFlt (govKi 0, govKd 0)", ""]
    hk = {}
    for r in feas:
        if r["govKi"] == 0 and r["govKd"] == 0 and r["govKp"] > hk.get(r["govFlt"], {}).get("govKp", -1):
            hk[r["govFlt"]] = r
    lines.append(table(sorted(hk.values(), key=lambda r: r["govFlt"]),
                       [*GAINS, "cost", "worst_ring_decay", "worst_ring_decay_at"]))
    (out / "summary.md").write_text("\n".join(lines) + "\n")


def bench_rank(spec: dict, folders: dict[str, str]) -> list[dict]:
    """Total cost per set from sweep.py results of the bench YAMLs (one folder
    per cost scenario), in the order the sets appear."""
    totals: dict[int, dict] = {}
    for s, folder in folders.items():
        sc = spec["scenarios"][s]
        if sc["role"] != "cost":
            raise SearchError(f"{s} is not a cost scenario")
        for r in csv.DictReader(open(Path(folder) / "metrics.csv")):
            m = {k: float(v) for k, v in r.items() if v not in ("", None) and _isnum(v)}
            t = totals.setdefault(int(r["set"]), {"set": int(r["set"]), **{k: m.get(k) for k in GAINS},
                                                  "cost": 0.0})
            c = scenario_cost(sc, m)
            t[f"cost_{s}"] = c
            t["cost"] += float(sc.get("weight", 1.0)) * c
    return list(totals.values())


def _isnum(v: str) -> bool:
    try:
        float(v)
        return True
    except ValueError:
        return False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("spec")
    ap.add_argument("--out", help="folder for the tables, summary and bench YAMLs")
    ap.add_argument("--zombie", help="Stm32-vcu tree (default ZOMBIE_DIR or ../Stm32-vcu)")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--top", type=int, default=3, help="candidates in the final check and bench YAMLs")
    ap.add_argument("--rank", nargs="+", metavar="SCENARIO=FOLDER",
                    help="score sweep.py results of the bench YAMLs instead of searching")
    a = ap.parse_args(argv)
    try:
        spec = load_spec(open(a.spec).read())
        if a.rank:
            rows = bench_rank(spec, dict(x.split("=", 1) for x in a.rank))
            for i, r in enumerate(sorted(rows, key=lambda r: r["cost"]), 1):
                print(f"{i}. set {r['set']}: {label(r)}  cost {r['cost']:.1f}  " +
                      "  ".join(f"{k} {v:.1f}" for k, v in r.items() if k.startswith("cost_")))
            return 0
        if not a.out:
            raise SearchError("--out is needed for a search")
        import silport
        zdir = str(silport.zombie_dir(a.zombie))
        silport.build(Path(zdir))  # once, before the workers start
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "spec.yaml").write_text(open(a.spec).read())
        (out / "zombie.txt").write_text(f"{zdir}\n{silport.zombie_commit(Path(zdir))}\n")
        t0 = time.time()
        res = search(spec, out, zdir, a.jobs, a.top)
        print(f"done in {time.time() - t0:.0f} s; summary in {out / 'summary.md'}")
        for r in res["final"]:
            print(f"  {r['name']}: {label(r)}  feasible {r['feasible']}  cost {r['cost']:.1f}")
    except Exception as e:
        import silport
        if not isinstance(e, (SearchError, OSError, silport.SilError)):
            raise

        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
