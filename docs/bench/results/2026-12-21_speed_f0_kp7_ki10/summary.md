# Speed-mode tests in the harness, 2026-12-22

Zombie 7944807 (Stm32-vcu-speed-mode). Speed-mode parameters: `spdmax` 2100, `spdmaxrev` 1000, `spdrampup` 1500, `spdrampdn` 2000, `spdkp` 7, `spdki` 10, `spdff` 0, `spdflt` 0, `spdzero` 150, `spdzerofade` 300 (each test sets `throtmode` itself).
S1, S2, S6 and S11 on `road_c`, S1A on `road_a`; S3, S5 and S10 on the PTO plant (`road_c`, J 1.56: gear C plus an assumed 1 kg m2 implement); all but S11 with the road noise off. Tractor governor setup otherwise (revlim 2200, govKp 11, shift 4, regenmax -30).

11 of 15 rows pass (recorded only: S8's S1 at 20 ms and both at 40 ms, and S11).

| Test | Case | Result | Metrics | Criterion |
| --- | --- | --- | --- | --- |
| S1 |  | pass | start_err_rpm 0.5, overshoot_rpm 52.8, overshoot_pct 17.6, settle_s 0.91, iae_rpm_s 53.7, sign_changes 0 | overshoot <= 25 % of the step; within 25 rpm from 1.5 s after the ramp ends |
| S1A | S1 on road_a | **fail** | start_err_rpm 0.597, overshoot_rpm 116, overshoot_pct 38.8, settle_s nan, iae_rpm_s 343, sign_changes 0 | S1 on the heaviest gear: overshoot <= 30 % of the step; within 25 rpm in 3 s |
| S2 |  | pass | track_err_max_rpm 97.8, track_err_mean_rpm 20.1, final_sp_rpm 2100, final_rpm 2103, osc_p2p_rpm 17.2, iae_rpm_s 101 | pedal 0 -> 100 % in 5 s: tracking error <= 100 rpm during the ramp; no oscillation after (p2p <= 30 rpm) |
| S3 |  | **fail** | sag_rpm 118, t_min_s 0.61, recovery_s 1.2, cycles 0.5, iae_rpm_s 141, peak_torque_nm 100 | sag <= 150 rpm; back within 25 rpm 1 s after the load ramp ends; <= 2 cycles |
| S4 |  | pass | hold_err_max_rpm 5.5, peak_err_rpm 122, mean_req_pct -6.37, min_regen_margin_pct 17.2 | holds within 50 rpm on regen; request never below the tapered regen limit |
| S5 |  | **fail** | derated_min_rpm 849, derated_mean_req_pct 0, windup_flag_frac 1, overshoot_rpm 105, recovery_s 2.78, overshoot_pct 7 | overshoot after release <= 5 % of setpoint; windup flag set during the derate |
| S6 |  | pass | lift_sign_changes 1, faded yes, low_sign_changes 0, low_req_tick_rms_pct 0.35, low_mean_rpm 88.7 | one torque sign change per lift-off; fades below spdzero; no chatter at 2-4 % pedal |
| S7 | brake | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | pedal_fault | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | stale | pass | zero_ms 60, held_zero yes, int_reset_ms 60, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | dir_change | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S8 | S1 at rptdelay 20 | recorded | start_err_rpm 0.5, overshoot_rpm 67, overshoot_pct 22.3, settle_s 0.84, iae_rpm_s 54.8, sign_changes 0 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S3 at rptdelay 20 | **fail** | sag_rpm 124, t_min_s 0.59, recovery_s 1.15, cycles 0.5, iae_rpm_s 142, peak_torque_nm 102 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S1 at rptdelay 40 | recorded | start_err_rpm 0.5, overshoot_rpm 92.8, overshoot_pct 30.9, settle_s 0.73, iae_rpm_s 57.5, sign_changes 0 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S3 at rptdelay 40 | recorded | sag_rpm 132, t_min_s 0.56, recovery_s 1.1, cycles 0.5, iae_rpm_s 145, peak_torque_nm 104 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S9 |  | pass | rpm_when_asked 988, refused yes, flagged yes, accepted_rpm 0, accept_step_pct 0.4, speed_mode_rpm 620 | refused and flagged at 1000 rpm; accepted at standstill with no torque step |
| S10 | torque mode + governor | pass | ripple_rpm 125, mean_rpm 2093, peak_torque_nm 77.2, req_tick_rms_pct 0.239 | speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm |
| S10 | speed mode | pass | ripple_rpm 113, mean_rpm 2070, peak_torque_nm 76.1, req_tick_rms_pct 0.214 | speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm |
| S11 | road noise on road_c | recorded | shaft_p2p_rpm 72.3, req_tick_rms_pct 0.646, req_tick_rms_nm 3.31, req_p2p_nm 74.3 | recorded only: shaft ripple and request jitter from the road noise at 1500 rpm |

Simulator overrides: none (rigid driveline, no backlash). Not covered in the harness yet (plan M11): a two-channel pedal, the pedal on the Zombie's analogue input.
