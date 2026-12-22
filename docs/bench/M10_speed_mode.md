# M10: speed mode, harness first (21 Dec 2026)

> **Run virtually on 22 Dec 2026. For the real board, follow [BENCH_SESSION.md](BENCH_SESSION.md) instead of the steps here.**

Phase 2 (plan sections 13 and 14), started harness-first at Ben's request: speed mode on the Zombie, its host tests, and the ten speed-mode tests S1–S10 in the software-in-the-loop harness. Nothing here has run on the bench yet.

| Part | State |
| --- | --- |
| Zombie code | Built in a worktree, `C:\Users\benay\Documents\GitHub\Stm32-vcu-speed-mode`, on a new branch `speed-mode` off `Tractor-RPM-limiting-testing` (`a05e984`). Pushed 22 Dec (`7944807`, `e64bc38`). Ben's own `Stm32-vcu` checkout is untouched. |
| Zombie host tests | 29 pass: the 18 existing ones, including `TestGovernorGolden` unchanged, and 11 new ones in `test/test_speedmode.cpp` |
| STM32 firmware | **Built 22 Dec 2026** at `7944807` with Arm GCC 16.2.Rel1, no warnings; not flashed. `stm32_vcu.bin` is 95,056 bytes (`a05e984`: 92,220), about 23 kB short of the CAN map pages. RAM left for stack is 5,552 bytes (was 6,128). All 153 parameters fit the 255-slot save page. **The files at the worktree root were rebuilt the same day with the easing parameters (M11, `e64bc38`): 95,496 bytes, 155 parameters** |
| Harness | Runs speed mode when the Zombie tree has it; S1–S10 run from `tools/speed_tests.py` in about 8 s |
| Torque mode | Unchanged: the golden test passes through the harness against both trees, and a torque-mode road run's bus log is byte for byte the same from `a05e984` and from `speed-mode` |

## What was built in the Zombie

| File | Change |
| --- | --- |
| `include/speedmode.h`, `src/speedmode.cpp` | New: the speed loop, its exits, zero fade, mode change and anti-windup. Plain C++ on `Param` and `Throttle`, so the host tests and the harness run the firmware's own code |
| `include/param_prj.h` | `CAT_SPEEDMODE`, parameters 165–175 (`throtmode`, `spdmax`, `spdmaxrev`, `spdrampup`, `spdrampdn`, `spdkp`, `spdki`, `spdff`, `spdflt`, `spdzero`, `spdzerofade`) with the plan's ranges and placeholders; spot values 2130–2133 (`spdtgt`, `spdsp`, `spdint`, `spdout`). Next free IDs are now 176 and 2134 |
| `include/throttle.h`, `src/throttle.cpp` | `Throttle::PedalPercent`: the start of `CalcThrottle` (normalise, deadband) on its own. `CalcThrottle` is unchanged |
| `src/utils.cpp` | `GetUserThrottleCommand` records the pedal for speed mode once a channel passes its checks. `ProcessThrottle` calls `SpeedMode::Step` before `SpeedLimitCommand` and `SpeedMode::PostChain` after the final clamp |
| `src/stm32_vcu.cpp` | `SendGovLog` adds `0x4A4` (10 ms) and `0x4A5` (100 ms) while `throtmode` is 1. `Ms10Task` calls `SpeedMode::Exit` outside run mode |
| `src/leafinv.cpp` | `0x1DA` calls `SpeedMode::NotifySpeedFrame` for the stale-speed check |
| `include/govlog.h`, `src/govlog.cpp` | `Pack4A4`, `Pack4A5` |
| `Makefile`, `test/Makefile`, `test/test_list.h` | `speedmode.o`; the new test file |

With `throtmode` 0, the default, `Step` returns the torque-mode request unchanged and `PostChain` does nothing.

### The loop, per 10 ms tick

1. Pedal % after calibration and deadband (`PedalPercent`), from the channel torque mode would use.
2. `rpmTarget` = pedal × `spdmax` (`spdmaxrev` in reverse), clamped to `revlim`.
3. `rpmSp` ramps towards it at `spdrampup` or `spdrampdn` rpm/s.
4. Speed filter: `IIRFILTERF` with shift `spdflt` (0 is no filter).
5. Output = `spdkp`/100 × error + integral + `spdff`/1000 × `rpmSp`. The integral grows by `spdki`/100 × error × 0.01 each tick.
6. Clamp between the tapered regen limit (as `CalcThrottle`: `regenmax` faded from `regenrpm` to `regenendrpm`, none below 100 rpm, none in reverse unless `revRegen`) and `throtmax` (`throtmaxRev` in reverse). The integral has the same clamp.
7. The existing chain, unchanged: `SpeedLimitCommand`, the derates, `RampThrottle`, ±100.
8. `PostChain`: the integral takes the whole cut the chain made. What it cannot take, because it reached its floor, lowers `rpmSp` instead, never below the measured speed.

Gains are in percent of the `0x1D4` full scale, which is 2047 × 0.25 = 512 Nm (plan V1). So 1 % is 5.12 Nm, and the Leaf's 280 Nm is about 55 %.

### Choices beyond the plan (Ben to confirm)

1. **Brake** passes torque mode's brake request through (`CalcThrottle`'s `regenBrake` path), as the plan says. The loop restarts when the brake is released.
2. **Direction change holds zero torque until the motor is below 50 rpm**, also F → N → R. The plan says one step. Speed mode sees only |speed|, so a loop started in reverse while still rolling forward would push against the roll. The machine coasts (or the driver brakes) to a stop first.
3. **Pedal fault** is the pedal read failing: channel 1 out of range in single mode, or both channels in dual mode. With one bad channel in dual mode, speed mode runs on the other, as torque mode does (including its 50 % limp cap).
4. **Stale speed** is no `0x1DA` for more than 5 ticks. Only the Leaf class reports frames, so with any other inverter speed mode stays out (fails closed).
5. **Zero fade** blends to torque mode's own off-pedal request (`CalcThrottle` at pedal 0, the tapered regen, with its 50-sample pedal averaging). The integral is frozen while fading and cleared when fully faded.
6. **Re-entry** after any exit starts from the measured speed with the integral at 0, so there is no step.
7. **Setpoint tracking under a cut** (step 8 above). After a derate, the governor or `RampThrottle` lets go, the machine re-accelerates at `spdrampup` instead of stepping back to the old setpoint. It took S5's overshoot from 145 to 81 rpm.
8. **`0x4A4` and `0x4A5` go out while `throtmode` is 1**, in effect or still held, so a held change is visible.
9. **Own PI, not the governor code or `PiController`** (plan VERIFY). The governor is P + I + D with its over-limit clamp and is pinned by the golden test. The speed loop needs a clamp in both directions (the regen taper) and back-calculation. A small separate loop keeps `SpeedLimitCommand` untouched.

## Host tests (`test/test_speedmode.cpp`)

| Plan test | Test |
| --- | --- |
| 1 Torque mode unchanged | `TestTorqueModeUnchanged`: 400 mixed ticks with `throtmode` 0 return the input bit for bit; `TestGovernorGolden` itself is unchanged and passes |
| 2 Setpoint ramp | `TestSetpointRampsAtSpdrampup` (exactly 15 rpm a tick at 1500 rpm/s), `TestSetpointClampedToRevlim` |
| 3 Clamp | `TestOutputInsideClamp`: forward against `throtmax` and the regen taper, reverse against `throtmaxRev` and no regen |
| 4 Anti-windup | `TestAntiWindupUnderDerate` (5 s at 20 %), `TestSetpointWaitsUnderCut` (a derate to 0: setpoint held at 1321 rpm, as calculated) |
| 5 Exits | `TestExitsResetIntegralAndZeroTorque`: brake, pedal fault, neutral, park, direction change (held, through neutral, released below 50 rpm), stale, not in run mode; `TestReentryStartsFromMeasuredSpeed` |
| 6 Mode change | `TestModeChangeOnlyAtStandstill`: refused at 1000 rpm and with the pedal down, accepted at standstill with no step |
| Logging | `TestSpeedLogFrames`: `0x4A4` and `0x4A5` as the plan's table; `TestZeroFadeToOffPedalRequest` (30 ticks at `spdzerofade` 300) |

Run with `cd test && mingw32-make && ./test_vcu` in the worktree.

## Harness additions (this repo)

- `tools/silport.py` links `src/speedmode.cpp` and defines `ZSIDE_SPEEDMODE` when the tree has it. Other trees build as before.
- `tools/sil/zombie_side.cpp` mirrors the new `ProcessThrottle`, and `GetUserThrottleCommand` from the pot value on. In speed mode the harness pedal is the pedal after calibration and deadband, and `CalcThrottle` gets the matching pot value. Both `TemperatureDerate` calls now run (for S5), with `0x55A` decoded and `tmphs`/`tmpm` copied every tenth tick as `Ms100Task` does. At the simulator's 40 °C they never bind, so earlier results are unchanged.
- `tools/sil/sil_main.cpp` adds `pedal ramp <from> <to> <ms>`, `pedal fault`, `pedal ok`, `brake on|off`, `dir <1|-1|0|2>` and `drop1da on|off`, and logs the driver's inputs as `0x4B3` every tick (the frame plan M11 gives the simulator).
- `tools/dbc/leaf_sim.dbc`: `SPD_Fast_4A4`, `SPD_Slow_4A5` (flags split into signals, `SpdExit` with value names) and `SIM_Driver_4B3`. `CANLOG_IDS` includes all three.
- The simulator's `zset` now also takes `throtmode` and the `spd*` parameters (IDs 165–175), so the bench steps below run from the console. A Zombie without speed mode refuses them.
- `tools/speed_tests.py` runs S1–S10 and writes `results.csv`, `summary.md` and each run's bus log.
- `tools/selftest.py`: speed_tests' metrics on known signals; with a speed-mode tree, S7 and S9 must pass (no gain setting may fail them). 63 checks with the speed-mode tree, 61 without.

## Harness results

Three runs are kept in `docs/bench/results/`. All are scored with the test settings Ben has decided (21 Dec 2026):
- **Plants: tune for the gears and PTO work; neutral is rarely used.**
  - S1, S2 and S6 run on `road_c` (gear C, 4 low, J 0.56: the lightest measured gear), with the road noise off.
  - S1A, new, repeats S1 on `road_a` (gear A, 5 high, J 3.5), also with the noise off. It has its own limits, 30 % overshoot and 3 s to settle (Ben, 22 Dec; `S1A_OVERSHOOT_PCT`, `S1A_SETTLE_S`).
  - S3, S5 and S10 run on the **PTO plant**: gear C plus the implement's inertia as the motor sees it. That is J at the PTO shaft ÷ 3.33², since 1800 motor rpm is 540 PTO rpm. The implement's inertia is a **placeholder**, `PTO_IMPL_J` = 1.0 kg·m² (about 11 kg·m² at the PTO shaft), until P1 or a flywheel figure gives the real one. S3 is PTO engagement: 60 Nm over 500 ms with the implement's inertia added, J 0.56 → 1.56. S10 puts the baler's plunger pulses (150 Nm, 700 ms, 40 %) on J 1.56.
  - S11, new and recorded only, holds 1500 rpm on `road_c` with its fitted road noise on.
  - S4 still runs on `default`.
- **Why inertia, not steady torque.** Ben noted that PTO work in a low gear needs steady torque, like gear A. In the harness a steady load changes nothing: 22, 80 or 150 Nm at J 0.56 give the same step response, since the integral holds it. Only J slows the loop: at `spdkp` 7, `spdki` 10, J 0.56 settles in 0.9 s, 1.5 in 2.0 s and 3.5 in 5.3 s.
- **S1 overshoot limit:** 25 % of the step (`S1_OVERSHOOT_PCT`). **S1 at 20 ms report delay:** recorded as margin, like both 40 ms runs.
- **`spdmax`:** `revlim` − 100, so 2100. The tests keep the plan's shaft speeds; S2 ramps the pedal 0 → 100 % in 5 s.

| Test | Placeholders (`spdflt` 4, `spdkp` 2, `spdki` 1) | `spdflt` 0, `spdkp` 7, `spdki` 10 (best before the PTO plant) | **`spdflt` 0, `spdkp` 14, `spdki` 18** |
| --- | --- | --- | --- |
| S1 step 600 → 900 rpm, gear C | fail: 24 %, settles in 3.1 s | pass: 18 %, 0.91 s | pass: 18 %, 0.28 s |
| S1A the same, gear A | fail: 23 %, not settled in 5 s | fail: 39 %, not settled in 5 s | pass: 28 %, settles in 2.3 s |
| S2 pedal 0 → 100 %, gear C | fail: 306 rpm worst tracking | pass: 98 rpm, 17 rpm p2p after | pass: 57 rpm, 9 rpm p2p |
| S3 PTO engagement at 1500 rpm | fail: sag 386 rpm, back in 5.1 s | fail: sag 118 rpm, back in 1.2 s | pass: sag 64 rpm, 0.77 s |
| S4 overrun, −40 Nm at 1200 rpm | fail: 150 rpm off | pass: 5.5 rpm off | pass: 4 rpm off |
| S5 derate to 0 for 5 s, PTO plant | fail: no recovery | fail: overshoot 7 % | pass: 4.0 % |
| S6 lift-off, then 60 ↔ 120 rpm, gear C | pass | pass | pass |
| S7 safety exits | pass | pass | pass |
| S8 S3 at 20 ms report delay | fail | fail: back in 1.15 s | pass: sag 66 rpm, 0.73 s |
| S8 recorded margin | | S3 at 40 ms back in 1.1 s | S1 at 20 ms 33 %, at 40 ms 55 %; S3 at 40 ms sag 65 rpm, 0.70 s |
| S9 mode change | pass | pass | pass |
| S10 baler on the PTO plant, against torque mode (125 rpm ripple, 77 Nm peak) | pass: 107 rpm, 73 Nm | pass: 113 rpm, 76 Nm | pass: 112 rpm, 91 Nm |
| S11 road noise, gear C (recorded) | 0.2 Nm a tick, shaft 10 rpm p2p | 3.3 Nm a tick, 72 rpm p2p | 7.4 Nm a tick, 155 rpm p2p |
| Counted rows passing | 8 of 15 | 11 of 15 | **15 of 15** |

**The sweep.** It covered `spdflt` 0–2, `spdkp` 6–30 and `spdki` 4–30 (240 settings). With the 22 Dec limits for S10 and S1A, 14 of them pass every counted row.
- The PTO plant needs `spdkp` 12 or more for S3 and S5. `spdkp` 7 fails both, and lower `spdki` fails S3's recovery.
- From `spdkp` 12 up, the settings that pass S3 and S5 pass everything counted.
- From `spdkp` 22 up, S3 at 40 ms sags more than 200 rpm, so the latency margin is gone.
- **`spdkp` 14, `spdki` 18 is the recommended setting.** Of the settings that pass and recover in S3 with real margin (0.77 s or less), it passes the least road-noise jitter (7.4 Nm a tick). `spdkp` 16 and 18 with `spdki` 18 recover S3 just as fast and hold gear A better (24 and 21 %), but jitter rises to 8.6 and 10.0 Nm and S1 at 40 ms gets worse.
- `spdkp` 12, `spdki` 14 passes the same rows with less road-noise jitter (6.1 Nm), but recovers in S3 at 0.98 s against the 1.0 s limit.

**The implement's inertia (22 Dec 2026, `tools/speed_inertia.py`, `results/2026-12-22_speed_inertia/`).** The 1.0 kg·m² is a guess, so S3, S5 and S10 were rerun at seven inertias and 28 gain pairs (`spdflt` 0). For `spdkp` 14, `spdki` 18:

| Implement J at the motor (at the PTO shaft), kg·m² | S3 back in (limit 1.0 s) | S5 overshoot (limit 5 %) | S10 ripple, speed / torque mode | S10 peak, speed / torque mode |
| --- | --- | --- | --- | --- |
| 0 | 0.70 s | **6.9 %** | 238 / 597 rpm | 147 / 153 Nm |
| 0.3 (3) | 0.71 s | **7.2 %** | 183 / 279 rpm | 121 / 101 Nm |
| 0.6 (7) | 0.73 s | **5.6 %** | 147 / 183 rpm | 105 / 86 Nm |
| 1.0 (11) | 0.77 s | 4.0 % | 112 / 125 rpm | 91 / 77 Nm |
| 1.5 (17) | 0.82 s | 2.8 % | 85 / 91 rpm | 82 / 72 Nm |
| 2.0 (22) | 0.88 s | 2.3 % | 68 / 71 rpm | 77 / 70 Nm |
| 3.0 (33) | 0.98 s | 2.5 % | 48 / 49 rpm | 71 / 67 Nm |

- It passes S3 and S5 from 1.0 to 3.0. Below 1.0 it misses only S5, by up to 2.2 points. S3 sags 64–66 rpm throughout and keeps its margin at 40 ms.
- `spdkp` 16 or 18 with `spdki` 18 passes S3 and S5 from 0.6 to 3.0, but costs more S10 peak torque, road-noise jitter and S1 margin at 40 ms (59 and 63 % against 55). `spdkp` 22 covers 0 to 3.0, but S3 sags over 240 rpm at 40 ms.
- `spdkp` 14, `spdki` 18 stays the recommendation unless the implement turns out lighter than 1.0; then use `spdkp` 16.
- **S10:** speed mode's ripple advantage is large on a light implement and almost gone on a heavy one (2 % at 3.0), because the implement's inertia already smooths the pulses. Every one of the 196 runs passes the 200 Nm limit; the highest peak is 174 Nm, at `spdkp` 22 with no implement inertia.

**S10's rule (Ben, 22 Dec 2026):** less speed ripple than torque mode, and peak motor torque of 200 Nm or less (`S10_PEAK_NM`; the motor gives 280). It was "no more peak torque than torque mode", which failed at every useful gain, because holding the speed tighter takes more torque.

**Backlash (22 Dec, `docs/bench/M11_simulator_additions.md`).** Everything above is on a rigid driveline. With the driveline the road log suggests, `spdkp` 14, `spdki` 18 passes up to a 7° gap, but it hunts across the gap on softer shafts the log still allows. Easing the torque through zero (`spdease` 3, `spdeaserate` 40; new, off by default) cures it up to at least 10° on every such shaft. Use it with these gains on the bench and the tractor.

**S1A, gear A.** No setting settles it in S1's 1.5 s, hence its own limits; the best is 1.7–2.0 s, at `spdkp` 18–22. A loop's speed of response falls as 1/J, and gear A is J 3.5. This also stands for heavy PTO work. The inertia sweep above shows S3 and S5 still pass at an implement J of 3.0, with S3 close to its limit (0.98 s).

**Road noise (S11).** The higher gains pass more of the road oscillation into the request: 7.4 Nm a tick against 3.3. In the harness the noise is on the reported speed, while on the tractor it is real shaft motion, so this shows the trend, not the tractor's figure.

`noload` no longer gates anything. The recommended setting is unstable there, which Ben accepts since neutral is rarely used.

Rerun:

```text
python tools/speed_tests.py --zombie ../Stm32-vcu-speed-mode
python tools/speed_tests.py --zombie ../Stm32-vcu-speed-mode --set spdflt=0 --set spdkp=7 --set spdki=10
python tools/speed_tests.py --zombie ../Stm32-vcu-speed-mode --set spdflt=0 --set spdkp=14 --set spdki=18
```

## Findings

1. **(Superseded by the move to gear plants.) No one PI setting passes S1 on `noload` and S3.** `noload` is J 0.055; S3 runs J 0.30 rising to 0.60. S1 on `noload` passes only at `spdki` 0.5 or less with `spdkp` 1–3, where S3 sags 340–730 rpm. The plan's S1 was written when `noload` meant J 0.30 (now `default`), so `--light default` runs it that way. Even there the best setting overshoots 18 %, inside the loosened 25 %. The best setting is unstable on `noload` (see above).
2. **The remaining S1 overshoot (and S5's 5.4 %) is the integral catching up on the ramp.** While `rpmSp` ramps, the speed lags, the integral collects that lag, and it overshoots once the ramp stops. Feed-forward on the setpoint value (`spdff`) does not remove it. Options were (a) acceleration feed-forward, J × ramp rate (a new parameter; J depends on the gear, 0.56–3.5 on the road), (b) P on the measured speed rather than the error (setpoint weighting), or (c) a looser S1 target. Ben chose (c), 25 %, with S1 at 20 ms report delay recorded as margin.
3. **A slow speed filter costs margin.** The best results came at `spdflt` 0 or 1. At 2 and 3 only `spdkp` 8 with `spdki` 20 passed S3, and at 3 that setting sagged 632 rpm in S3 at 20 ms report delay. Shift 4, the governor's 155 ms, was tried only at the placeholders.
4. **A setpoint at `revlim` brings the governor in.** The governor's output reaches 0 at `revlim`, so the shaft holds below it by the governor's droop, and two loops hold the same speed. In the harness at full pedal:

   | Gains, plant | Setpoint at `revlim` (`spdmax` 3000) | Setpoint 100 rpm below (`spdmax` 2100) |
   | --- | --- | --- |
   | Placeholders, `noload` | 2147 rpm, 146 rpm p2p, governor binding 8 % of ticks | 2099 rpm, 15 rpm p2p, governor idle |
   | Placeholders, `default` | 2175 rpm, 49 rpm p2p, binding 16 % | 2088 rpm, 42 rpm p2p, idle |
   | `spdkp` 7, `spdki` 10, `default` | 2183 rpm, 1 rpm p2p, binding 95 % | 2100 rpm, 2 rpm p2p, idle |

   **Ben chose (21 Dec) to set `spdmax` to `revlim` − 100.** This is a setting, not code: full pedal is then 2100 rpm, the governor stays a backstop, and the whole pedal travel is used. At `spdmax` 3000, the pedal above 73 % did nothing. Keep `spdmax` at least 100 rpm under `revlim` whenever either changes. The parameter's default is still the plan's placeholder, 3000.
5. **Existing Zombie code: the 50 % temperature derate zone is 1/16 °C wide.** `TemperatureDerate` compares `Param::Get` values, which are fixed point × 32, so `tempMax + 2.0f` adds 2/32 °C. Any over-temperature of 1 °C or more cuts the request to zero. Ben: leave it as it is. S5 therefore derates to 0, not 50 %.
6. **The off-pedal request speed mode fades to carries `CalcThrottle`'s pedal averaging.** S9 shows 0.4 % for about half a second after the switch at standstill, from the averaged earlier pedal.

## Bench procedure (Ben)

Needs the STM32 firmware flashed to the bench Zombie (`stm32_vcu.bin` or `.hex` at the worktree root, built 22 Dec; build commands in `CLAUDE.md`), and the sim flashed from this repo (the `zset` whitelist changed). Keep this to the bench: no tractor until M13, and then not before S7 passes on the bench.

1. **Parameters.** After flashing, the new IDs 165–175 have their defaults (`throtmode` 0). Check that `govFlt`, `revlim` and the governor gains still read as before. Nothing moved, but the ID 162 clash is a reason to look.
2. **Torque mode unchanged.** Run `tools/scripts/bench_road_c.yaml` from M5d (`docs/bench/M5d_gain_search.md`) and `--rank` it. Its costs should match the harness reference as closely as the bench did before.
3. **Speed mode on.** Bench pot at 0, motor stopped: `preset default`, `zset GovLog 1`, `zset throtmode 1`, `canlog 1`. Then `zset spdmax 2100` (`revlim` − 100), `zset spdflt 0`, `zset spdkp 14`, `zset spdki 18`, `zset spdease 3`, `zset spdeaserate 40`. Raise the pot to about 30 %. The motor should settle near 30 % × 2100 = 630 rpm, after the pot's own calibration and the 10 % deadband. These gains are unstable on the `noload` preset (see the harness results): keep to `default`, `road_b` or `road_c`.
4. **Logs.** `python tools/loglib.py <bus.log>` should list the `SPD_Fast_4A4` and `SPD_Slow_4A5` signals (the M10 acceptance: they decode through the DBC). `SpdSetpoint` should follow the pot at the ramp rate.
5. **Exits by hand.** Brake input, if wired: `SpdExit` 1 and the request to the brake regen path. Direction switch to neutral: `SpdExit` 3 and zero torque. `zset throtmode 0` while turning: `SpdModeHeld` 1, and the change takes effect only after the pot is back at 0 and the motor has stopped.
6. Stale speed, pedal fault and direction change while moving are covered by the harness (S7). The sim will not drive the pedal or brake (Ben, 22 Dec), so on the bench try only what you can trigger by hand.

## Decisions for Ben

1. Choices 1–9 above, especially the direction-change hold (2) and setpoint tracking (7).
2. ~~What to do about the S1 overshoot~~: loosened to 25 % (Ben, 21 Dec), and S1 at 20 ms report delay recorded as margin rather than a pass or fail (32 % at the best setting).
3. ~~Which plant S1 and S2 should use~~: the gears (Ben, 21 Dec: neutral is rarely used). S1, S2 and S6 on `road_c`, S1A on `road_a`, S11 recorded.
4. ~~What to do about gear A (S1A)~~: its own limits, 30 % overshoot and 3 s to settle (Ben, 22 Dec). Gain scheduling or J-scaled feed-forward would need a gear or inertia signal the Zombie lacks.
5. ~~Whether S10's peak-torque rule stays~~: replaced with a 200 Nm limit (Ben, 22 Dec).
6. The implement's inertia for the PTO plant (placeholder 1.0 kg·m² at the motor): from P1, or the implement's flywheel figure divided by 11.1.
7. ~~Whether to clamp the setpoint below `revlim`~~: `spdmax` set to `revlim` − 100 (Ben, 21 Dec; finding 4).
8. ~~Whether to fix the 50 % temperature derate zone (finding 5)~~: left as it is (Ben, 21 Dec).
9. ~~When to commit the Zombie worktree, and whether to push `speed-mode`~~: pushed to `SomersetEV/Stm32-vcu` (Ben, 22 Dec).
