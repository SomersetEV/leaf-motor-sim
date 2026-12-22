# Speed-mode tests in the harness, 2026-12-22

Zombie 7944807+dirty (Stm32-vcu-speed-mode). Speed-mode parameters: `spdmax` 2100, `spdmaxrev` 1000, `spdrampup` 1500, `spdrampdn` 2000, `spdkp` 14, `spdki` 18, `spdff` 0, `spdflt` 0, `spdzero` 150, `spdzerofade` 300, `spdease` 3, `spdeaserate` 40 (each test sets `throtmode` itself).
S1, S2, S6 and S11 on `road_c`, S1A on `road_a`; S3, S5 and S10 on the PTO plant (`road_c`, J 1.56: gear C plus an assumed 1 kg m2 implement); all but S11 with the road noise off. Tractor governor setup otherwise (revlim 2200, govKp 11, shift 4, regenmax -30).

15 of 15 rows pass (recorded only: S8's S1 at 20 ms and both at 40 ms, and S11).

| Test | Case | Result | Metrics | Criterion |
| --- | --- | --- | --- | --- |
| S1 |  | pass | start_err_rpm 0.5, overshoot_rpm 55.5, overshoot_pct 18.5, settle_s 0.3, iae_rpm_s 30.1, sign_changes 0 | overshoot <= 25 % of the step; within 25 rpm from 1.5 s after the ramp ends |
| S1A | S1 on road_a | pass | start_err_rpm 0, overshoot_rpm 82.5, overshoot_pct 27.5, settle_s 2.33, iae_rpm_s 182, sign_changes 0 | S1 on the heaviest gear: overshoot <= 30 % of the step; within 25 rpm in 3 s |
| S2 |  | pass | track_err_max_rpm 59.8, track_err_mean_rpm 12.6, final_sp_rpm 2100, final_rpm 2102, osc_p2p_rpm 9, iae_rpm_s 62.8 | pedal 0 -> 100 % in 5 s: tracking error <= 100 rpm during the ramp; no oscillation after (p2p <= 30 rpm) |
| S3 |  | pass | sag_rpm 64, t_min_s 0.51, recovery_s 0.77, cycles 0, iae_rpm_s 64.1, peak_torque_nm 93 | sag <= 150 rpm; back within 25 rpm 1 s after the load ramp ends; <= 2 cycles |
| S4 |  | pass | hold_err_max_rpm 4.5, peak_err_rpm 160, mean_req_pct -6.37, min_regen_margin_pct 4.67 | holds within 50 rpm on regen; request never below the tapered regen limit |
| S5 |  | pass | derated_min_rpm 846, derated_mean_req_pct 0, windup_flag_frac 1, overshoot_rpm 57.5, recovery_s 1.89, overshoot_pct 3.83 | overshoot after release <= 5 % of setpoint; windup flag set during the derate |
| S6 |  | pass | lift_sign_changes 1, faded yes, low_sign_changes 0, low_req_tick_rms_pct 0.577, low_mean_rpm 94.7 | one torque sign change per lift-off; fades below spdzero; no chatter at 2-4 % pedal |
| S7 | brake | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | pedal_fault | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | stale | pass | zero_ms 60, held_zero yes, int_reset_ms 60, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S7 | dir_change | pass | zero_ms 10, held_zero yes, int_reset_ms 10, exit_logged yes | zero torque (or brake regen) within 20 ms of the exit; integral reset; exit reason logged |
| S8 | S1 at rptdelay 20 | recorded | start_err_rpm 0, overshoot_rpm 102, overshoot_pct 34, settle_s 0.75, iae_rpm_s 49.7, sign_changes 2 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S3 at rptdelay 20 | pass | sag_rpm 65.5, t_min_s 0.52, recovery_s 0.73, cycles 0, iae_rpm_s 64.2, peak_torque_nm 94 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S1 at rptdelay 40 | recorded | start_err_rpm 0, overshoot_rpm 168, overshoot_pct 56.1, settle_s 1.31, iae_rpm_s 79.5, sign_changes 4 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S8 | S3 at rptdelay 40 | recorded | sag_rpm 65, t_min_s 0.5, recovery_s 0.7, cycles 0, iae_rpm_s 64.1, peak_torque_nm 94.9 | S3 passes at rptdelay 20 ms; S1 at 20 ms and both at 40 ms recorded as the margin |
| S9 |  | pass | rpm_when_asked 988, refused yes, flagged yes, accepted_rpm 0, accept_step_pct 0.4, speed_mode_rpm 418 | refused and flagged at 1000 rpm; accepted at standstill with no torque step |
| S10 | torque mode + governor | pass | ripple_rpm 125, mean_rpm 2093, peak_torque_nm 77.2, req_tick_rms_pct 0.239 | speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm |
| S10 | speed mode | pass | ripple_rpm 112, mean_rpm 2050, peak_torque_nm 91.3, req_tick_rms_pct 0.413 | speed ripple lower than torque mode with the governor; peak motor torque <= 200 Nm |
| S11 | road noise on road_c | recorded | shaft_p2p_rpm 146, req_tick_rms_pct 1.55, req_tick_rms_nm 7.94, req_p2p_nm 122 | recorded only: shaft ripple and request jitter from the road noise at 1500 rpm |

Simulator overrides: none (rigid driveline, no backlash). Not covered in the harness yet (plan M11): a two-channel pedal, the pedal on the Zombie's analogue input.
