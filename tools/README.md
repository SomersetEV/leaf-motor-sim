# PC tools

These turn tractor CAN logs into simulator parameters and load profiles, compare tractor and bench runs, and script bench tests. See plan section 9.

```text
python -m pip install -r requirements.txt
python selftest.py          # needs g++ on PATH; checks every tool against synthetic logs
```

| Script | Input | Output |
| --- | --- | --- |
| `loglib.py` | SavvyCAN CSV, candump log (`-l` or `-ta`), or telematics `session_XXXX.csv` (detected; `--format` overrides) | Named signals on a 10 ms grid; reports dropped `0x4A1` frames and gaps in each message's stream |
| `extract_params.py` | R1 and R2 logs (or R3 for the implement) | `params.json` with `J`, `Tc`, `b`, `c`, and a fit plot |
| `make_profile.py` | R5, R6 or R7 log, plus `params.json` | Profile CSV for `/profiles/` on the SD card |
| `compare_runs.py` | A tractor log and a bench log of the same scenario | Metrics table and overlay plot |
| `run_script.py` | YAML script and the simulator's serial port | Timed console commands. `--stream-out` saves the CSV stream and `--canlog-out` the bus log (`canlog 1`, candump format, readable by `loglib`). Bench scripts are in `scripts/` |
| `sweep.py` | Sweep YAML and the simulator's serial port | M5a: runs Zombie gain sets over SDO (`zset`) against a preset or SD profile, logs each run with `canlog`, and writes `metrics.csv`. It scores the no-load phase, the loaded phase, and the ring after the load comes off (`tail_s`: period, decay, phase margin), plus `cost`. A set can also set simulator model parameters (`sim: {noise: 5}`). `repeats: N` runs each set N times and writes `metrics_summary.csv`. Restores the original gains at the end. Examples: `scripts/sweep_*.yaml`; results in `../docs/bench/results/` |
| `fit_noise.py` | Tractor logs with `0x1DA` | Fits the simulator's band-limited speed noise (`noise`, `noise_fc`, `noise_bw`) so the governor filter passes as much of it as of the tractor's ripple, and prints the check at each filter shift (plan I6) |
| `metrics.py` | Arrays | Shared metrics, including `ring_after_step`, `phase_margin_deg` and `cost()`, the one score shared by sweeps, the harness and the gain search |
| `silport.py` | The Stm32-vcu tree (`--zombie`, `ZOMBIE_DIR` or `../Stm32-vcu`) | Builds the software-in-the-loop harness (`sil/`: the Zombie's own governor code against the simulator's own tick) and runs it as a console port in simulated time, so `sweep.py` and `run_script.py` take `--port sil`. `--golden` runs the Zombie's governor golden test through it (plan M5c) |
| `sil_check.py` | Result folders from `../docs/bench/results/` | Re-runs each sweep through the harness at the bench's pedal and loop delay, and judges stroke ripple and ring period against the bench. `--loopcalc` checks `loopcalc.py` against the harness |
| `sil_replay.py` | A no-load bench log with GovLog frames | Replays its pedal and Zombie settings through the harness from rest and compares the rings, as for the M4 pedal tests |
| `tune_search.py` | A search spec (`scripts/search_m5d.yaml`) | M5d: searches the governor gains over the harness (grid, then Nelder-Mead) against hard limits at robustness corners and a cost on the road scenarios, then checks the top three over the whole box. Writes ranked tables, `summary.md` and a bench sweep YAML per scenario. `--rank` scores the bench runs of those YAMLs. Results in `../docs/bench/results/*_m5d_search*` |
| `speed_tests.py` | A Stm32-vcu tree on branch `speed-mode` (`--zombie`) | Phase 2: runs the speed-mode tests S1–S10 (plan section 14) in the harness, one fresh harness per test, and scores them against the plan's pass criteria. `--set spdkp=6` etc. for gains, `--light` for the S1/S2 plant. Writes `results.csv`, `summary.md` and each run's bus log. Results in `../docs/bench/results/*_speed_*` |
| `speed_inertia.py` | Same tree | Phase 2: sweeps the PTO implement's inertia against the speed-mode gains over S3, S5 and S10 (about 40 s). For one inertia use `speed_tests.py --impl-j` |
| `speed_backlash.py` | Same tree | M11: sweeps driveline backlash and shaft stiffness against the speed-mode gains (about 30 s) |
| `m10_check.py` | A bus log from `scripts/m10_*.yaml` or `m5e_tregen.yaml` | PASS or FAIL per check, for the board and the harness alike |
| `loopcalc.py` | `govKp`, `govKi`, `govKd`, `govFlt`, J, `tau`, extra delay | Crossover, phase and gain margins, and the ring period and keep per cycle of the linear loop (exact discrete-time model, plan section 16). Comma lists make a table. Not for PI loops at `revlim`, where the governor acts as a relay |

## Typical flow

```text
python extract_params.py r1_*.csv r2_*.csv -o params.json
python make_profile.py r6_baling.csv params.json -o ../sd_card/profiles/baling.csv --start 20
python compare_runs.py r4_tractor.csv r4_bench.csv --plot r4.png --csv r4.csv
```

`extract_params.py` prints the `set` commands for the simulator console. Type them, then `save`.

## What the fit can and cannot tell you

- From speed and torque request alone, only J / kT is identifiable. That ratio sets loop behaviour, so the bench stays valid. Reported torque (`0x1DA`) and shunt DC power in tractor logs have since confirmed kT = 0.25 Nm per bit (plan V1 and V3, 8 Nov 2026), so absolute values hold with the default `--kt`.
- The motor model uses `--kt`, `--tau`, `--tmax` and `--pmax`. `--kt` is confirmed, and `--tau` 30 ms agrees with the 20–30 ms lag seen between request and reported torque. `--tmax` 280 Nm and `--pmax` 80 kW are confirmed by Ben (plan V2, 21 Dec 2026).
- The torque-to-speed alignment depends on log timing, so `extract_params.py` tries delays of −2 to +2 ticks and keeps the best fit. The choice is recorded in `params.json`, and `make_profile.py` reuses it.
- A profile is the load at the speed the tractor actually ran. When testing gains that move speed far from it, use `profile exp`.

## Self-test

`selftest.py` compiles `synth/synth_log.cpp` together with the firmware's plain C++ libraries (`lib/`). It generates logs from the simulator's own plant with known parameters, then checks the following:
- the fit recovers `J`, `Tc`, `b` and `c` within 5 % (the plan's criterion; it currently achieves about 0.1 %);
- a generated baler profile matches the true load;
- the profile parses and replays through the firmware's profile code;
- dropped-frame counting, candump and telematics parsing, the metrics (including ring decay, phase margin and `cost`), and `run_script` timing;
- the Python mirror of the speed noise (`simmodel.speed_noise`) against the firmware's own `lib/sensor`;
- `sweep.py` against a fake console: replies matched to their commands with canlog lines and late replies mixed in, the integral cleared, gains restored after an error, and repeats summarised;
- `loopcalc.py` against the M4 bench rings and the 3 Nov `govKp` sweep's stability limit;
- the harness (when the Stm32-vcu tree is there): the Zombie's golden test through it, a 3 Nov bench run reproduced to within 1 %, its loop delay, and `loopcalc.py` against it;
- `tune_search.py`: the grid, the corners, judging and ranking against the limits, and the bench YAML; with the harness, its fast mode against the polled run, and a case repeated exactly;
- `speed_tests.py`: settling time, crossings, the regen taper and script timing on known values; with a Zombie tree that has speed mode, S7 (every safety exit) and S9 (mode change), which no gain setting may fail.

## Telematics logs

The LilyGo telematics logger writes `session_XXXX.csv` with millisecond timestamps: ms since boot until the phone sets the clock, then unix ms, with a `TIME_SYNC` row giving the mapping. `loglib` converts the boot-time rows with it, so `t = 0` is the first frame and the summary prints the wall-clock start. Check the gap counts in the summary before fitting. The logs of 7 Nov 2026 kept only about 15 % of frames in run mode (0.3 s bursts about every 2 s, plan V6), which is too little for `extract_params` or `make_profile`. Ben has since fixed the logger (10 Nov). The bursts are enough for `fit_noise.py`, which needs only 0.3 s at a time.
