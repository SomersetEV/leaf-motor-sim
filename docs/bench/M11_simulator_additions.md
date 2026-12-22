# M11: simulator additions for speed mode

> **Run virtually on 22 Dec 2026. For the real board, follow [BENCH_SESSION.md](BENCH_SESSION.md) instead of the steps here.**

Phase 2 (plan section 14). The parts: backlash, `0x4B3` on the real bus, `rptdelay` and overrun. `rptdelay` and overrun (`load grad` with a negative value) already exist.

| Part | State (22 Dec 2026) |
| --- | --- |
| Backlash and shaft | Built in `lib/plant`, so in the firmware and the harness. Native tests pass, the firmware builds, not on the bench yet |
| `0x4B3` | Harness only, now with the backlash state. The firmware does not send it yet |
| Scripted pedal, pedal fault, brake output | **Dropped (Ben, 22 Dec 2026): the sim will not drive the pedal.** Ben works the bench pot by hand. Exact pedal steps, pedal fault and brake timing stay harness tests |

## The driveline model

With `backlash` above 0, `J` splits into a motor side (`Jmot`) and the rest, joined by a springy, damped shaft with a dead angle. The reported speed is the motor side's. Friction of up to 4.8 Nm (measured in neutral) acts on the motor side; the rest of `Tc`, `b`, `c` and every load act beyond the gap. Everything is referred to the motor shaft.

| Parameter | Default | Source |
| --- | --- | --- |
| `backlash` | 0° (rigid: the old model, bit for bit) | Unmeasured. The road log allows up to about 10° |
| `Jmot` | 0.055 kg·m² | Measured in neutral, 14 Nov |
| `kshaft` | 1200 Nm/rad | Weak best fit to the 22 Nov road log |
| `zshaft` | 0.3 (damping ratio) | Same |

If `J` is not above `Jmot` (the `noload` and `neutral` presets), the shaft stays rigid.

## What the road log says about the driveline

`docs/tractor/driveline_fit.py`, output in `docs/tractor/results/2026-12-22/`. It fits the model's motor speed to torque steps and torque reversals, above 4 Hz.

- **Stiffness and damping.** The tractor shows no driveline ringing. A soft or lightly damped shaft fits clearly worse: in gear A, 300 Nm/rad at damping 0.1 gives 14.3 rpm RMS against 10.4 for the best (1200 at 0.2). Above about 600 Nm/rad the fit is flat, so 1200 is a weak best, not a measurement.
- **Gap.** 20° and above fits worse in all three gears (gear C: 23.4 rpm against 18.4 at 3°). 0–10° cannot be told apart reliably.

## What it does to speed mode

`tools/speed_backlash.py`, results in `docs/bench/results/2026-12-22_speed_backlash/`. Failed tests by gap, `spdflt` 0:

| `spdkp`, `spdki` | Shaft (Nm/rad, damping) | 0° | 3° | 5° | 7° | 10° | 20° |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 14, 18 | 1200, 0.3 (best fit) | – | – | – | – | S5 S6 | S6 |
| 14, 18 | 300, 0.4 | | S3 S6 | S3 S4 S5 S6 | S1A S4 S5 | six | five |
| 14, 18 | 600, 0.2 | | S3 S5 | five | five | S1A S3 S4 S6 | S1A S3 S4 S6 |
| 12, 14 | 1200, 0.3 (best fit) | – | – | – | – | S5 | S4 S6 |
| 12, 14 | 300, 0.4 | | – | – | – | S4 | S4 S6 |
| 12, 14 | 600, 0.2 | | S5 | S1A | S1A S4 S6 | S1A S4 S5 S6 | S1A S4 S6 |

(300, 0.4 and 600, 0.2 are the worst shafts the log still allows.)

1. **The failure is hunting across the gap.** While torque passes through zero, the motor is off the driveline and the loop sees J 0.055, on which these gains are unstable, as in neutral. In the worst cases the speed swings by over 1000 rpm and setpoint tracking drags the setpoint down.
2. **`spdkp` 14, `spdki` 18 passes only on the best-fit shaft, up to 7°.** That is inside what the log allows, but so are shafts and gaps where it fails.
3. **`spdkp` 12, `spdki` 14 is safer:** it also passes on the softer shaft, up to 7°. But S3 recovers in 0.97 s against the 1.0 s limit, and it misses that limit if the implement's inertia is 1.5 kg·m² or more (M10 doc). `spdkp` 7 mostly avoids the hunting but already fails S1A, S3 and S5 when rigid.
4. **So gains alone do not cover it.** Easing the torque through zero does; see the next section.
5. **The bench rig cannot settle this without the real numbers.** Set the gap with `set backlash`; the bench result is only as good as the gap.

## Easing the torque through zero (22 Dec 2026, at Ben's request, harness only)

Built in the Zombie's `SpeedMode` on branch `speed-mode` (`e64bc38`), **off by default**. While the request is within `spdease` % of zero, it moves by at most `spdeaserate` %/s, so the gap closes gently. Outside that band nothing changes, and the integral is frozen while the request is held back.

| Parameter | ID | Default | Recommended |
| --- | --- | --- | --- |
| `spdease` (%, 0 = off) | 176 | 0 | 3 |
| `spdeaserate` (%/s) | 177 | 40 | 40 |

With `spdease` 3 and `spdeaserate` 40, all eight counted tests, S1 to S6 with S1A, and S10 (`docs/bench/results/2026-12-22_speed_backlash_ease/`):

| `spdkp`, `spdki` | 0–10°, all three shafts | 20° |
| --- | --- | --- |
| **14, 18** | **all pass** | all but S4 on the 600, 0.2 shaft |
| 12, 14 | all pass | all but S4 on the 600, 0.2 shaft |

- Worst road-noise swing (S11) at 14, 18 up to 10°: 165 rpm, against 1406 without easing. That is close to the rigid driveline's 155.
- On a rigid driveline 14, 18 still passes all 15 counted rows (`2026-12-22_speed_ease3_40/`). S1 at 40 ms report delay, recorded only, goes from 55 to 56 %.
- With an implement J of 2.0 kg·m², 14, 18 still passes everything up to 10°. 12, 14 fails S3 there, so **14, 18 stays the recommendation**.
- **Safety exits are not slowed:** S7 is unchanged at 10 ms (60 ms for stale speed), and a host test holds that at the slowest easing. The regen taper, the governor and the derates also still cut at once.
- With `spdease` 0 the harness results are identical to before. 31 host tests pass, and the STM32 firmware builds.
- **Tuning matters.** 20 %/s is too slow at 14, 18: S4 (overrun) fails. A 1 % band is too narrow. 3 % and 60 %/s behaves like 40.
- **Two other methods were tried and dropped:** hysteresis on the sign of the torque (still hunted), and a lower gain just after a crossing (chattered in S6).

- **It does not cure neutral.** On `noload` the gains still hunt (S2 767 rpm p2p, against 1167 without easing).

The cost is that torque takes about 0.15 s to pass from +3 to −3 %, on a pedal lift for example.

## Measuring the gap on the tractor (Ben)

No driving needed. Do it with the HV system off and isolated, the wheels chocked and the parking brake on.

1. Put it in 4 low, clutch engaged.
2. Mark the motor shaft or coupling, and a fixed point beside it.
3. Turn the shaft by hand one way until it stops at light resistance, and mark it; then the other way, and mark it. Do not lever against the stop: past it you are winding up the shaft.
4. The angle between the marks is `backlash`. Repeat three times, and in 4 high and 5 high.

If the shaft cannot be reached or turned by hand, a slow torque reversal log would do it when the tractor is back on the road.

## Bench check (Ben)

1. Flash the sim. **Saved parameters are ignored once** (the stored layout changed), so set any you had saved again. `params` ends with `backlash=0 Jmot=0.055 kshaft=1200 zshaft=0.3`.
2. With `backlash` 0, any earlier bench script should give the results it gave before.
3. `stat` during a run with `set backlash 10`: `jitter_max_us` should stay near 7–8 µs and `overruns` at 0. The model does up to eight inner steps per sub-step, which has not been timed on the ESP32.
