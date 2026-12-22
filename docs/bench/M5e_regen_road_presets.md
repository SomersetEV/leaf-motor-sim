# M5e bench test: regen limit, neutral and road presets

> **Run virtually on 22 Dec 2026. For the real board, follow [BENCH_SESSION.md](BENCH_SESSION.md) instead of the steps here.**

**Goal (plan section 16, M5e, as revised on 22 Nov 2026):** check on the bench the plant's new regen limit `Tregen`, the `neutral` preset (the tractor's shaft in neutral with the inverter's neutral behaviour), and the three road presets `road_a`, `road_b` and `road_c` built from the 22 Nov road runs (`docs/tractor/road_2026-11-22.md`). Each has a harness prediction to compare against.

Same wiring as M5a: the Zombie in Run mode, the pedal clamped at 100 %, and the Due **unpowered**. Claude can run every step over COM3.

## What is new

| Item | Detail |
| --- | --- |
| `Tregen` | `set Tregen <Nm>`, 0–1000: a limit on torque that opposes rotation, applied with `Tmax`/`Pmax` before the lag. At standstill every request counts as motoring. The default, 1000, never binds, so every earlier preset, sweep and harness result is unchanged. |
| `neutral` | Preset 6: `noload`'s shaft (J 0.055, Tc 4.8, b 0.045) with `Tmax` 28, `tau` 60 and `Tregen` 0. `noload` itself is unchanged. |
| `road_a`, `road_b`, `road_c` | Presets 7–9: the tractor in gear on a level road. J 3.5, 0.85 and 0.56; road load 37, 25 and 22 Nm as `Tc` (b 0); the 2.4–2.6 Hz road oscillation as band noise on the reported speed (`noise` 11.6, 37.4 and 33.9). |
| Sweeps | `tools/scripts/sweep_road_a.yaml`, `_b`, `_c`: the governor at full pedal against D3's hill scaled to each gear, nine gain sets each. Harness results are in `docs/tractor/results/2026-11-22/sweeps/`. |
| NVS | The saved-parameter layout changed (`Tregen`). **On the first boot after flashing, parameters saved with `save` are ignored and the defaults load.** Re-enter and `save` anything you rely on. |

## Steps

1. **Flash and check the parameters.** `pio run -e tcan485 -t upload --upload-port COM3`, then `params`. The list ends with `rptdelay=0 Tregen=1000`, and the ranges show `Tregen Nm 0 .. 1000`. `presets` lists `neutral road_a road_b road_c` after `default`.

2. **The regen limit by itself** (pedal unclamped for this step). `preset default`, `set J 2`, `canlog 1`, bring the shaft to about 2000 rpm and let the pedal go. If the Zombie asks for regen on release (the request in `0x1D4` goes negative, as the tractor's does with `regenmax` −20), the speed falls as fast as that allows. `set Tregen 5` and repeat: the coast takes visibly longer, and the motor torque in `0x4B0` stays at −5 Nm or above while the shaft turns forward, whatever the request. If the bench Zombie gives no regen on release, the two coasts look the same and the check is step 3. `preset default` puts `Tregen` back to 1000. (Don't test this with a negative `load grad`: with regen capped, an overrunning load drives the model shaft to thousands of rpm.)

3. **The neutral preset at the tractor's gains.** `zset govKp 11`, `zset govKi 0`, `zset govKd 0`, `zset govFlt 4`, `preset neutral`, pedal clamped at 100 %, held for about 12 s at the limit with `canlog 1` capturing. Then the same at `govFlt` 2. The harness's predictions (`analyse_tractor.py step --pedal 100 --tau 60 --Tmax 28 --Tregen 0 --J 0.055 --Tc 4.8 --b 0.045`; `regenmax` makes no difference with `Tregen` 0):

   | `govFlt` | First peak | Hunting | Peak to peak | Period |
   | --- | --- | --- | --- | --- |
   | 4 | 2585 rpm | 1844–2477 rpm | 634 rpm | 0.69 s |
   | 2 | 2328 | 2026–2306 | 280 | 0.39 s |

   **Pass:** the period within 10 % of the harness at each shift (plan section 16, M5e acceptance). The tractor itself hunted at 0.73 s (14 Nov) and 0.66 s (22 Nov) at shift 4, but at 0.27–0.31 s at shift 2 (N1), so at shift 2 the bench is expected to match the harness, not the tractor (`road_2026-11-22.md`, section 6). `analyse_tractor.py hunt <canlog> --plot` gives the bench's numbers.

4. **Road sweeps, gear C first.** From `tools/`:

   ```text
   ..\.venv\Scripts\python sweep.py scripts\sweep_road_c.yaml --port COM3 --out <folder>
   ```

   Nine sets of about 95 s, about 15 minutes per gear; then `_b` and `_a` if time allows. Compare `metrics.csv` row by row with `docs/tractor/results/2026-11-22/sweeps/road_c/metrics.csv`, at equal `loop_ticks` (the harness is always 3):
   - `load_rms_err_rpm`, `load_min_rpm` and `load_max_over_rpm` within 10 % or 15 rpm, whichever is larger;
   - `model_stroke_p2p_rpm` (the model's own shaft, without the noise) within 20 % or 5 rpm;
   - `peak_integral_pct` 0 on the `govKi` 0 sets, `dropped_4a1` 0.

   The noise restarts from the same seed on every `preset`, so the bench and the harness see the same noise sequence; only timing differs.

5. **Results into the repo.** Copy each `metrics.csv` with its YAML into `docs/bench/results/<date>_<sweep name>/`, as in `docs/bench/results/README.md`. Keep the bus logs outside git.

## What the harness already says (22 Nov 2026)

From the three road sweeps in the harness. Shaft ripple is `model_stroke_p2p_rpm` (the model's true speed, so only what the governor adds; the road oscillation itself is on the reported speed only), error is `load_rms_err_rpm` against `revlim` over the hill:

| Gear | Kp 11, `govFlt` 4 (today) | `govFlt` 2 | `govKi` 1 | Kp 20 | Kp 6 |
| --- | --- | --- | --- | --- | --- |
| A: ripple / error, rpm | 1.6 / 188 | 3.5 / 187 | 27 / 49 | 3.3 / 104 | 6.8 / 285 |
| B | 19 / 108 | 40 / 111 | 74 / 72 | 43 / 74 | 14 / 145 |
| C | 34 / 93 | 77 / 100 | 106 / 85 | 111 / 86 | 22 / 118 |

With the road noise off (set 9), the ripple in B and C is 0.5 rpm: all of it is the road oscillation passed through the governor. The discussion is in `docs/tractor/road_2026-11-22.md`, section 11.
