# Bench sweep results

One folder per sweep, named `<date>_<sweep name>`, so every number quoted in `docs/bench/` traces to a file (plan item I2). Each folder holds:

| File | What it is |
| --- | --- |
| `<sweep>.yaml` | The sweep exactly as run, copied from `tools/scripts/` |
| `metrics.csv` | The table `tools/sweep.py` wrote at the time |
| `metrics_rescored.csv` | The same bus logs scored again by the current `sweep.score()`, with the later metrics (no-load torque jitter, error, torque effort, `cost`) |
| `metrics_summary.csv` | Only for sweeps run with `repeats`: the mean and standard deviation per set |

The bus logs (`run_NN_bus.log`, a few MB each) stay out of git. For the 3 Nov 2026 sweeps they are on Ben's PC in `D:/Downloads/leaf sim testing logs/`, in the folder with the sweep's name. The one exception is `sweep_kp_baler`, whose logs are in `sweep_kp_baler_4`: folders `_1` to `_3` were plumbing runs and are not results. To re-score them:

```text
cd tools
..\.venv\Scripts\python -c "import sweep; print(sweep.score(r'<folder>\run_01_bus.log', 2200))"
```

## What is here

| Folder | Sweep | Quoted in |
| --- | --- | --- |
| `2026-11-03_sweep_kp_baler` | `govKp` 8–18, P only, placeholder baler | `M5a_sdo_sweeps.md` |
| `2026-11-03_sweep_ki_baler` | `govKi` 0–4 at `govKp` 11 | `M5a_sdo_sweeps.md` |
| `2026-11-03_sweep_flt_baler` | `govFlt` 4, 3, 2 at `govKp` 11, `govKi` 1 | `M5a_sdo_sweeps.md`, plan V5 |
| `2026-11-03_sweep_kd_baler` | `govKd` 0–4 at shift 2 | `M5a_sdo_sweeps.md` |
| `2026-11-03_sweep_noise_baler` | White speed noise 0, 5 and 15 rpm at shifts 4 and 2 | `M5a_sdo_sweeps.md`, plan V5. The no-load torque jitter figures are `noload_treq_tick_rms_nm` in the re-scored table. |

Gain search results (`tools/tune_search.py`, harness only, no bench yet) have their own files: `spec.yaml`, `grid.csv`, `refine.csv`, `final.csv`, `summary.md`, the bench YAMLs `bench_<scenario>.yaml` and `zombie.txt`. `cases.csv`, every case, is kept out of git.

| Folder | Search | Quoted in |
| --- | --- | --- |
| `2026-12-21_m5d_search` | `search_m5d.yaml`: 780 candidates, the plan's robustness box | `M5d_gain_search.md`, plan section 16 |
| `2026-12-21_m5d_search_mild` | `search_m5d_mild.yaml`: P only, a milder light corner | `M5d_gain_search.md` |

Speed-mode test runs (`tools/speed_tests.py`, Phase 2, harness only; `spdmax` 2100, S1 at 25 %, S1 at 20 ms recorded only; S1, S2, S6 and S11 on `road_c`, S1A on `road_a`, S3, S5 and S10 on the PTO plant, `road_c` with J 1.56) keep `results.csv` and `summary.md`; each run's bus logs (`S*.log`, about 6 MB a folder) are kept out of git.

| Folder | Run | Quoted in |
| --- | --- | --- |
| `2026-12-21_speed_placeholder` | The plan's placeholder gains | `M10_speed_mode.md` |
| `2026-12-21_speed_f0_kp7_ki10` | `spdflt` 0, `spdkp` 7, `spdki` 10: the best before the PTO plant, for comparison | `M10_speed_mode.md` |
| `2026-12-21_speed_f0_kp14_ki18` | `spdflt` 0, `spdkp` 14, `spdki` 18: recommended; passes every counted row | `M10_speed_mode.md` |
| `2026-12-22_speed_inertia` | S3, S5 and S10 at implement J 0–3.0 against 28 gain pairs (`tools/speed_inertia.py`) | `M10_speed_mode.md` |
| `2026-12-22_speed_backlash` | Eight tests at gaps of 0–20° on three shafts against four gain pairs (`tools/speed_backlash.py`) | `M11_simulator_additions.md` |
| `2026-12-22_speed_backlash_ease` | The same with `spdease` 3, `spdeaserate` 40 | `M11_simulator_additions.md` |
| `2026-12-22_virtual_bench` | Every outstanding bench procedure run in the harness on `e64bc38`: transcripts, `checks.txt`, sweep tables | `BENCH_SESSION.md` |
| `2026-12-22_speed_ease3_40` | The full suite, rigid driveline, at `spdkp` 14, `spdki` 18 with that easing: 15 of 15 | `M11_simulator_additions.md` |

The first road sweeps (`sweep_road.yaml`, from 8 Nov) are not here. Their results are not valid (see `CLAUDE.md`), and the sweep has changed since.
