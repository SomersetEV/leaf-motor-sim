# Speed-mode tests in the harness, 2026-12-22

Zombie 7944807 (Stm32-vcu-speed-mode). Speed-mode parameters: `spdmax` 2100, `spdmaxrev` 1000, `spdrampup` 1500, `spdrampdn` 2000, `spdkp` 2, `spdki` 1, `spdff` 0, `spdflt` 4, `spdzero` 150, `spdzerofade` 300 (each test sets `throtmode` itself).
S1, S2, S6 and S11 on `road_c`, S1A on `road_a`; S3, S5 and S10 on the PTO plant (`road_c`, J 1.56: gear C plus an assumed 1 kg m2 implement); all but S11 with the road noise off. Tractor governor setup otherwise (revlim 2200, govKp 11, shift 4, regenmax -30).

8 of 15 rows pass (recorded only: S8's S1 at 20 ms and both at 40 ms, and S11).

| Test | Case | Result | Metrics | Criterion |
| --- | --- | --- | --- | --- |
| S1 |  | **fail** | start_err_rpm 2.46, overshoot_rpm 70.5, overshoot_pct 23.5, settle_s 3.13, iae_rpm_s 215, sign_changes 0 | overshoot <= 25 % of the step; within 25 rpm from 1.5 s after the ramp ends |
| S1A | S1 on road_a | **fail** | start_err_rpm -35, overshoot_rpm 68.3, overshoot_pct 22.8, settle_s nan, iae_rpm_s 690, sign_changes 0 | S1 on the heaviest gear: overshoot <= 30 % of the step; within 25 rpm in 3 s |
| S2 |  | **fail** | track_err_max_rpm 306, track_err_mean_rpm 120, final_sp_rpm 2100, final_rpm 2034, osc_p2p_rpm 85.3, iae_rpm_s 601 | pedal 0 -> 100 % in 5 s: tracking error <= 100 rpm during the ramp; no oscillation after (p2p <= 30 rpm) |
| S3 |  | **fail** | sag_rpm 386, t_min_s 1.73, recovery_s 5.13, cycles 0, iae_rpm_s 1336, peak_torque_nm 102 | sag <= 150 rpm; back within 25 rpm 1 s after the load ramp ends; <= 2 cycles |
| S4 |  | **fail** | hold_err_max_rpm 150, peak_err_rpm 424, mean_req_pct -6.51, min_regen_margin_pct 17.3 | holds within 50 rpm on regen; request never below the tapered regen limit |
| S5 |  | **fail** | derated_min_rpm 1142, derated_mean_req_pct 0, windup_flag_frac 0.979, overshoot_rpm 44, recovery_s nan, overshoot_pct 2.93 | overshoot after release <= 5 % of setpoint; windup flag set during the derate |
| S6 |  | pass | lift_sign_changes 1, faded yes, low_sign_changes 0, low_req_tick_rms_pct 0.0936, low_mean_rpm 23.5 | one torque sign change per lift-off; fades below spdzero; no chatter at 2-4 % pedal |
| S7 | brake | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | pedal_fault | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | stale | pass | zero_ms 60, held_zero yes, int_reset_ms 60, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | dir_change | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S8 | S1 at rptdelay 20 | recorded | start_err_rpm 2.39, overshoot_rpm 75, overshoot_pct 25, settle_s 3.06, iae_rpm_s 217, sign_changes 0 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S3 at rptdelay 20 | **fail** | sag_rpm 392, t_min_s 1.76, recovery_s 5.08, cycles 0, iae_rpm_s 1339, peak_torque_nm 102 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S1 at rptdelay 40 | recorded | start_err_rpm 2.03, overshoot_rpm 81, overshoot_pct 27, settle_s 2.98, iae_rpm_s 219, sign_changes 0 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S3 at rptdelay 40 | recorded | sag_rpm 396, t_min_s 1.71, recovery_s 5.03, cycles 0, iae_rpm_s 1343, peak_torque_nm 103 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S9 |  | pass | rpm_when_asked 988, refused yes, flagged yes, accepted_rpm 0, accept_step_pct 0.4, speed_mode_rpm 591 | refused and flagged at 1000 rpm; accepted at standstill with no torque step |
| S10 | torque mode + governor | pass | ripple_rpm 125, mean_rpm 2093, peak_torque_nm 77.2, req_tick_rms_pct 0.239 | speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm |
| S10 | speed mode | pass | ripple_rpm 107, mean_rpm 2061, peak_torque_nm 73.1, req_tick_rms_pct 0.0487 | speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm |
| S11 | road noise on road_c | recorded | shaft_p2p_rpm 9.5, req_tick_rms_pct 0.0354, req_tick_rms_nm 0.181, req_p2p_nm 6.45 | recorded only: shaft ripple and request jitter from the road noise at 1500 rpm |

Simulator overrides: none (rigid driveline, no backlash). Not covered in the harness yet (plan M11): a two-channel pedal, the pedal on the Zombie's analogue input.
