# M5d: gain search over the harness, and its bench check

> **Run virtually on 22 Dec 2026. For the real board, follow [BENCH_SESSION.md](BENCH_SESSION.md) instead of the steps here.**

**Goal (plan section 16, M5d):** search the governor's gains in the software-in-the-loop harness for one setting that serves the tractor in every gear, and produce a ranked table. Then confirm the top three on the bench **in the same order**, which is the acceptance test.

Built 21 Dec 2026 with the tractor off the road, so it is judged on the measured road plants from 22 Nov (gears A, B and C), not on PTO work. The results are in `docs/bench/results/2026-12-21_m5d_search/` (the plan's robustness box) and `2026-12-21_m5d_search_mild/` (a milder box, for comparison).

## What was built

| Item | Detail |
| --- | --- |
| `tools/tune_search.py` | The search. Each case is one `sweep.run_set` in a fresh harness process, so the bench YAMLs it writes run unchanged through `sweep.py`. Cases run in parallel, one per core: the full grid, 780 candidates and 9,360 cases, takes about 9 minutes. |
| `tools/scripts/search_m5d.yaml` | The spec: grid, robustness corners, hard limits and scenarios. |
| `tools/scripts/search_m5d_mild.yaml` | The same with a milder light corner, P-only candidates only. |
| `SilPort.fast` | The harness advances in one step per pump instead of 1 ms polls, about 40 times faster. The road C set gives the same metrics to within 0.01 % (`selftest.py` checks it on a step case). `sweep.py --port sil` still polls by default, so earlier harness results are unchanged. |
| `sweep.score` | Adds `tail_over_rpm`, the highest model speed after the load comes off, minus `revlim`. The no-load window now stops 50 ms before the load event: the last grid sample before it was already pulled toward the loaded speed by interpolation, which put up to 11 rpm of false no-load ripple into `noload_p2p_rpm`. Re-scored old sweeps can only show less. |
| `metrics.ROAD_COST_WEIGHTS` | The road cost: mean error + shaft ripple + 10 × tick-to-tick torque jitter. |
| Self-test | Eight new checks (58 in all): the grid, the corners, judging and ranking, the bench YAML; with the harness, fast mode against polled, and a case repeated bit for bit. |

## How the search judges a setting

- **Variables:** `govKp` 3–20, `govKi` 0, 0.5 and 1, `govKd` 0, 0.5 and 1, `govFlt` 1–4, `govImax` 60 and 100 (only with `govKi` above 0).
- **Hard limits**, on a noise-free 100 Nm load-off step in each gear (about a PTO disengage) at three corners. The corners are nominal; *light* (J × 0.7, `tau` 45 ms, +20 ms report delay), the plan's robustness box; and *heavy* (J × 1.4, 20 ms, 0). The limits:
  - the ring keeps under 0.25 of each cycle (plan section 16);
  - the overshoot after the step stays under 200 rpm above `revlim` (**placeholder: the plan leaves this limit to Ben**);
  - the no-load speed settles within 20 rpm peak to peak before the step.
- **Cost**, at nominal: the three road sweeps of 22 Nov (`sweep_road_{a,b,c}.yaml`: full pedal, level road, D3's hill scaled to the gear, with the road oscillation). Cost is mean error from `revlim` + shaft ripple (the model's own speed, so only what the governor adds) + 10 × tick-to-tick torque jitter, summed over the three gears. **The weights are a starting point for Ben.**
- **Refinement:** Nelder-Mead over `govKp`, `govKi` and `govKd` from the best point at each of the top three `govFlt` values.
- **Final check:** the top three, which must differ in structure or by 25 % in `govKp`, and today's setting run over the whole box (J 0.7/1/1.4 × `tau` 20/30/45 × delay 0/10/20). The placeholder baler and the neutral shaft are reported beside them.

## What the harness says

**1. Gear C at the light corner sets every limit.** All feasible candidates are limited there, by ring decay. The light corner stands for a lighter gear than C (4 low; the lower gears are lighter still) with a slow inverter and the bench's extra delay.

**2. Today's setting fails, even at nominal by a hair.** Kp 11 at shift 4 rings at 0.25 per cycle in gear C at nominal (`loopcalc` said 0.26), 0.47 at J × 0.7, and 0.97 at the light corner, nearly unstable, with 398 rpm of overshoot. Gear A passes everywhere; gear B fails only at J × 0.7 with extra lag or delay (up to 0.46 at the light corner).

**3. Robustness costs road performance, because the cost is mostly P-only droop.** With the limits judged at nominal only, the best setting is Kp 10 at shift 4 (cost 401 against today's 383), essentially today's. Over the box:

| Box | Best feasible | Cost | Highest feasible `govKp` (P only) at shift 1 / 2 / 3 / 4 |
| --- | --- | --- | --- |
| Nominal only | Kp 10, shift 4 | 401 | — |
| Mild (J × 0.85, 45 ms, +10 ms) | Kp 9, shift 3 | 475 | 14 / 11 / 9 / 7 |
| Plan (J × 0.7, 45 ms, +20 ms) | Kp 10, shift 1 | 519 | 10 / 8 / 6 / 5 |
| Today, Kp 11, shift 4 (infeasible) | — | 383 | — |

A faster filter buys stability margin, so a shift-1 or shift-2 setting keeps a high `govKp` and the droop error in gear A low. It also passes more of the 2.5 Hz road oscillation in B and C into the torque: shift 1 at Kp 10 gives 66 rpm of shaft ripple in C against 34 today, and three times the torque jitter. Staying at shift 4 means Kp 5 under the plan's box, and twice the droop error in A (317 rpm mean error against 145).

**4. `govKi` and `govKd` never win.** Every candidate with `govKi` above 0 fails at every corner. Once the load comes off, the integral that carried it has to unwind through the `MIN(0, P + I + D)` clamp at `revlim`, so the shaft relay-hunts there: 20–37 peaks in 5 s, each keeping 0.8–1.0 of the last. This is M5c finding 3, and it stays until candidate change G5. `govKd` 0.5 never improves a feasible setting.

**5. Neutral favours a fast filter.** On the `neutral` preset at full pedal, Kp 10 at shift 1 hunts at 2070–2260 rpm with a 0.30 s period, against 1840–2480 rpm and 0.70 s today. N1 on the tractor (shift 2) showed the same direction.

**What this means:** no fixed setting is both as good as today on the road and robust to a 30 % lighter shaft. The answer depends on the robustness box, the overshoot limit and the cost weights, which are Ben's to set. Usable `govKp` scales with inertia, so the result is also an argument for scheduling `govKp` on inertia (G3, and Phase 3).

## Final candidates (plan's box)

From `final.csv`. Limits are judged over all 27 corners of the box; cost is at nominal. Shaft ripple and torque jitter are for gear C, the gear with the least margin.

| | Setting | Cost (A / B / C) | Worst ring decay (gear C, J × 0.7, 45 ms, +20 ms) | Worst overshoot | Gear C shaft ripple, torque jitter | Neutral hunting | Baler stroke ripple (placeholder) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| #1 | Kp 10, shift 1 | 519 (173 / 165 / 181) | 0.24 | 75 rpm | 66 rpm, 3.3 Nm | 2070–2260 rpm, 0.30 s | 219 rpm |
| #2 | Kp 8.25, shift 2 | 530 (202 / 160 / 167) | 0.24 | 88 rpm | 50 rpm, 2.2 Nm | 2020–2300 rpm, 0.39 s | 235 rpm |
| #3 | Kp 6.5, shift 3 | 564 (250 / 161 / 153) | 0.23 | 115 rpm | 29 rpm, 1.1 Nm | 1940–2360 rpm, 0.50 s | 239 rpm |
| Today | Kp 11, shift 4 | 383 (150 / 114 / 120) | **0.97** | **398 rpm** | 34 rpm, 1.1 Nm | 1840–2480 rpm, 0.70 s | 273 rpm |

The bench YAMLs are in the results folder: `bench_road_{a,b,c}.yaml` (cost, for the ranking) and `bench_step_{a,b,c}.yaml` (limits, each set at the three corners).

## Bench steps

Same wiring as M5a and M5e: the Zombie in Run mode, the pedal clamped at 100 %, and the Due **unpowered**. Claude can run every step over COM3. It needs the M5e firmware (the road presets), so do M5e step 1 first if it hasn't been flashed.

1. **Ranking, the acceptance test.** From `tools/`, for each gear:

   ```text
   ..\.venv\Scripts\python sweep.py ..\docs\bench\results\2026-12-21_m5d_search\bench_road_c.yaml --port COM3 --out <folder_c>
   ```

   Then the same for `bench_road_b.yaml` and `bench_road_a.yaml`. Each has four sets (the top three and today) of about 95 s, so about 7 minutes per gear. Then score the three folders together:

   ```text
   ..\.venv\Scripts\python tune_search.py scripts\search_m5d.yaml --rank road_a=<folder_a> road_b=<folder_b> road_c=<folder_c>
   ```

   The same three YAMLs through the polled harness (`--port sil`, as the bench is driven), scored with `--rank`, give #1 519.2, #2 529.6, #3 564.1, and today 383.7. Per gear, A / B / C: #1 173 / 165 / 181, #2 202 / 160 / 168, #3 250 / 161 / 153, today 150 / 114 / 120.

   **Pass:** #1, #2 and #3 come out in the same order as the harness; today's setting sits wherever its cost puts it, as it is not judged on limits here. If the order differs, compare each gear's cost with `final.csv` at equal `loop_ticks`, and treat the difference as a model fault to find (plan section 16). #1 and #2 differ by about 2 % in the harness, so a swap of those two alone is close to the bench's repeatability; repeat that gear with `repeats: 2` before calling it a fault.

2. **Limits at the corners, gear C.** `bench_step_c.yaml`: each candidate at nominal, light and heavy (the corners are set through `sim:`), 12 sets of about 25 s. Compare `ring_decay`, `ring_period_s` and `tail_over_rpm` with `cases.csv`, if kept, or a rerun of the spec. Expect decay within about 0.05 and period within 10 %. The light corner uses `rptdelay` 20, and the bench adds its own loop delay on top, so compare at `loop_ticks` 3.

3. **Results into the repo.** Copy each `metrics.csv` with its YAML into `docs/bench/results/<date>_m5d_bench_<scenario>/`. Keep the bus logs outside git.

## Decisions for Ben

- **The robustness box.** The plan's J × 0.7, `tau` 45 ms and +20 ms is what rules out today's setting. Is that the margin wanted, or is the mild box (J × 0.85, +10 ms) enough?
- **The overshoot limit** (placeholder 200 rpm above `revlim` after a 100 Nm load-off). It does not bind at present; ring decay does.
- **The cost weights** (1 rpm of mean error = 1 rpm of shaft ripple = 0.1 Nm RMS of torque jitter).
- **Whether to try shift 1 or 2 on the tractor in gear.** That is the V5 question again, now with a candidate gain: the `govFlt` 2 road session already planned would test it.

## Rerun

```text
cd tools
set ZOMBIE_DIR=<a05e984 export: git -C ..\..\Stm32-vcu archive a05e984 src include test, plus libopeninv>
..\.venv\Scripts\python tune_search.py scripts\search_m5d.yaml --out ..\docs\bench\results\<date>_m5d_search
```

`zombie.txt` in each results folder records the Zombie tree it ran against. `cases.csv` (every case, about 5 MB) is kept out of git.
