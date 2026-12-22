# The one real bench session

On 22 Dec 2026 Ben asked for as much as possible to be tested virtually. Everything the laptop can test has been run there, so this is the whole list for the real board. It replaces the separate bench steps in the M5b, M5d, M5e, M10 and M11 docs; those stay as the detail behind it.

It is about 13 minutes of running, plus flashing. **Bench only: no tractor until every step here passes.**

## Do this

The Zombie in Run mode, the sim on COM3, the Due **unpowered**, the pot at 0. From `tools/`. Run each script, move the pot when it says `*** NOW: ... ***`, then run its check. "About" is good enough for pot positions: the checks read what the pot really did.

1. **Save the Zombie's parameters** from the web interface, then flash it (`Stm32-vcu-speed-mode/stm32_vcu.bin`, `e64bc38`) and the sim (`pio run -e tcan485 -t upload --upload-port COM3`). Sim parameters kept with `save` are lost, because their layout changed.
2. **Settings survived (10 s).** Compare with the file you saved. `throtmode` must be 0, `govFlt` must be a small number such as 4 (not 2046) and the governor gains must be your own.

   ```text
   ..\.venv\Scripts\python run_script.py scripts\m10_1_params.yaml --port COM3
   ```

3. **CAN and timing (75 s).** Pot at 100 % for the whole run. Then type `stat` in the sim's console: this sim firmware does more in each tick, and its timing has not been measured on the board. The worst late wake should still be under about 50 µs (it was 7–8 µs).

   ```text
   ..\.venv\Scripts\python run_script.py scripts\m5b_report.yaml --port COM3 --canlog-out ..\logs\b3.log
   ..\.venv\Scripts\python m5b_check.py ..\logs\b3.log
   ```

4. **Torque mode is unchanged (7 min).** Pot at 100 % throughout. Compare `metrics.csv` with `docs/bench/results/2026-12-22_virtual_bench/m5d_c.csv`: `model_stroke_p2p_rpm` within 20 %, `load_rms_err_rpm` within 10 %, at equal `loop_ticks`.

   ```text
   ..\.venv\Scripts\python sweep.py ..\docs\bench\results\2026-12-21_m5d_search\bench_road_c.yaml --port COM3 --out ..\logs\b4
   ```

5. **Speed mode follows the pot (1 min).** Pot at 0 to start.

   ```text
   ..\.venv\Scripts\python run_script.py scripts\m10_3_speed_on.yaml --port COM3 --canlog-out ..\logs\b5.log
   ..\.venv\Scripts\python m10_check.py speed_on ..\logs\b5.log
   ```

6. **Safety exits (1 min).** Uses the brake input and the direction switch. If one isn't wired, ignore that prompt; the check says "not seen".

   ```text
   ..\.venv\Scripts\python run_script.py scripts\m10_5_exits.yaml --port COM3 --canlog-out ..\logs\b6.log
   ..\.venv\Scripts\python m10_check.py exits ..\logs\b6.log
   ```

7. **Load step and baler pulses in gear C (1 min).**

   ```text
   ..\.venv\Scripts\python run_script.py scripts\m10_7_loads.yaml --port COM3 --canlog-out ..\logs\b7.log
   ..\.venv\Scripts\python m10_check.py loads ..\logs\b7.log
   ```

8. **Pedal fault, by hand.** In speed mode, turning at about 30 % pot, unplug the pot's signal wire. The torque should go to zero and the motor coast. This matters most: the laptop scripts a fault as a flag, and cannot show that your wiring produces one. **If the motor speeds up instead, stop there and tell Claude.** Afterwards, `zset throtmode 0`.

Nothing `zset` changes is saved to the Zombie's flash, so a power cycle puts its saved settings back.

## Why the rest is not needed

All run on 22 Dec with the Zombie's `e64bc38` code. Results are in `results/2026-12-22_virtual_bench/` (`checks.txt` first); the bus logs are in `logs/virtual_bench_2026-12-22/`, outside git.

| Procedure | Virtual result | On the board |
| --- | --- | --- |
| M10 steps 1 and 3 to 5 | All checks pass | Steps 2, 5, 6 above |
| Loads in speed mode (new script) | 60 Nm step dips 66 rpm and recovers; baler pulses peak at 193 Nm | Step 7 |
| M11 easing, 10° gap, road noise | Off: hunts at 1,219 rpm p2p. On: 183 | Not needed |
| Torque mode, new firmware against old (`a05e984`) | 63 sweep runs and a whole bus log identical | Step 4, one gear |
| M5b step 2, report delay and noise | Pass, after a fix to the checker | Step 3 |
| M5b steps 3 and 4, repeatability and road sweep | Ripple within 0.2 rpm over three runs; no lost frames; integral 0, after a fix to `sweep.py` | Not needed |
| M5d ranking and corner limits | Costs equal the documented ones: 519.2, 529.6, 564.1, today 383.7 | Step 4 covers one gear |
| M5e step 2, `Tregen` | Motor torque held at −5.0 Nm; the slowdown takes 13.7 s, against 2.1 | Not needed |
| M5e step 3, neutral hunting | 633 rpm at 0.69 s and 279 rpm at 0.39 s, as predicted | Not needed |
| M5e step 4, road sweeps | 27 runs, no lost frames | Not needed |

The harness reproduced 22 real bench sets to within 0.5 % in November (`M5c_sil.md`), which is why one gear on the board is enough.

**The laptop cannot show:** that the firmware boots and keeps time on the Zombie's processor, that saved settings load correctly, real CAN timing, or how the pot, brake and direction inputs are wired. The pot's calibration is not modelled either. The harness is the same C++ source compiled for a PC, joined to copies of the glue code around it.

## Bugs the virtual run found

1. **`sweep.py` left some integral behind.** It cleared the integral before the previous set's `govKi` was turned off, so a `govKi` 0 set after a `govKi` 1 set could keep 2–8 %. In the 22 Nov road sweeps this flattered one row per gear, Kp 6 at shift 4; those are corrected in `docs/tractor/road_2026-11-22.md`. No conclusion changes, and the M5d search is unaffected.
2. **`m5b_check.py` could fail by luck.** It measured noise on an interpolated grid, which hides up to 30 % of white noise.
3. **`silport.py` shared one build** between Zombie code trees, so two could not run side by side. Each now has its own folder.

## Still needs the board, not urgent

- The `sd ls` reboot (M5b step 6, I10).
- `0x4B3` from the sim (M11) is not in the firmware yet. The checks above don't need it.
