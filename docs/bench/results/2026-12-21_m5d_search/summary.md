# M5d gain search

780 grid candidates, 51 feasible; 82 refinement evaluations; 10004 harness cases. Limits: ring_decay 0.25, tail_over_rpm 200, noload_p2p_rpm 20.

## Final candidates, limits over the whole robustness box

| name | govKp | govKi | govKd | govFlt | govImax | feasible | cost | cost_road_a | cost_road_b | cost_road_c | worst_ring_decay | worst_ring_decay_at | worst_tail_over_rpm | worst_noload_p2p_rpm | baler_cost | baler_stroke_p2p_rpm | baler_model_stroke_p2p_rpm | baler_droop_rpm | neutral_load_min_rpm | neutral_load_max_rpm | neutral_stroke_period_s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| #1 | 10 | 0 | 0 | 1 | 100 | True | 519 | 173 | 165 | 181 | 0.243 | step_c/box_J0.7_tau45_rptdelay20 | 74.5 | 0.5 | 175 | 219 | 199 | 103 | 2.07e+03 | 2.26e+03 | 0.304 |
| #2 | 8.25 | 0 | 0 | 2 | 100 | True | 530 | 202 | 160 | 167 | 0.237 | step_c/box_J0.7_tau45_rptdelay20 | 87.7 | 1 | 199 | 235 | 218 | 125 | 2.02e+03 | 2.3e+03 | 0.388 |
| #3 | 6.5 | 0 | 0 | 3 | 100 | True | 564 | 250 | 161 | 153 | 0.228 | step_c/box_J0.7_tau45_rptdelay20 | 115 | 1.34 | 229 | 239 | 227 | 158 | 1.94e+03 | 2.36e+03 | 0.499 |
| tractor today | 11 | 0 | 0 | 4 | 100 | False | 383 | 150 | 114 | 120 | 0.972 | step_c/box_J0.7_tau45_rptdelay20 | 398 | 50.5 | 185 | 273 | 261 | 94.2 | 1.84e+03 | 2.48e+03 | 0.699 |

## Best feasible grid candidates

| govKp | govKi | govKd | govFlt | govImax | cost | cost_road_a | cost_road_b | cost_road_c | worst_ring_decay | worst_ring_decay_at | worst_tail_over_rpm | worst_noload_p2p_rpm |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 10 | 0 | 0 | 1 | 100 | 519 | 173 | 165 | 181 | 0.243 | step_c/light | 74.5 | 0.5 |
| 9 | 0 | 0 | 1 | 100 | 529 | 190 | 164 | 175 | 0.213 | step_c/light | 62 | 0.5 |
| 8 | 0 | 0 | 2 | 100 | 535 | 208 | 161 | 167 | 0.219 | step_c/light | 83.5 | 0.5 |
| 8 | 0 | 0 | 1 | 100 | 549 | 210 | 167 | 171 | 0.139 | step_c/light | 46.3 | 0.5 |
| 7 | 0 | 0 | 2 | 100 | 568 | 235 | 167 | 165 | 0.168 | step_c/light | 64 | 0.5 |
| 7 | 0 | 0 | 1 | 100 | 581 | 237 | 173 | 171 | 0.0963 | step_c/light | 26.3 | 0.5 |
| 6 | 0 | 0 | 3 | 100 | 596 | 270 | 169 | 157 | 0.216 | step_c/light | 102 | 0.5 |
| 8 | 0 | 0.5 | 1 | 100 | 602 | 214 | 189 | 199 | 0.223 | step_c/light | 9.34 | 0.5 |
| 6 | 0 | 0 | 2 | 100 | 621 | 271 | 180 | 170 | 0.107 | step_c/light | 37.3 | 0.5 |
| 7 | 0 | 0.5 | 1 | 100 | 633 | 241 | 194 | 198 | 0.158 | step_c/light | -21 | 0.5 |
| 6 | 0 | 0 | 1 | 100 | 634 | 273 | 185 | 175 | 0 | step_a/nominal | -0.161 | 0.5 |
| 8 | 0 | 1 | 1 | 100 | 655 | 218 | 212 | 224 | 0.225 | step_c/light | -14.3 | 1.5 |
| 5 | 0 | 0 | 4 | 100 | 664 | 321 | 184 | 160 | 0.208 | step_c/light | 174 | 1 |
| 6 | 0 | 0.5 | 2 | 100 | 670 | 274 | 198 | 198 | 0.162 | step_c/light | -24 | 0.5 |
| 5 | 0 | 0.5 | 4 | 100 | 682 | 321 | 192 | 169 | 0.202 | step_c/light | 79.3 | 1.5 |

## Best feasible per govFlt and govKi (grid)

| govKp | govKi | govKd | govFlt | govImax | cost | cost_road_a | cost_road_b | cost_road_c | worst_ring_decay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 10 | 0 | 0 | 1 | 100 | 519 | 173 | 165 | 181 | 0.243 |
| 8 | 0 | 0 | 2 | 100 | 535 | 208 | 161 | 167 | 0.219 |
| 6 | 0 | 0 | 3 | 100 | 596 | 270 | 169 | 157 | 0.216 |
| 5 | 0 | 0 | 4 | 100 | 664 | 321 | 184 | 160 | 0.208 |

## Highest feasible govKp per govFlt (govKi 0, govKd 0)

| govKp | govKi | govKd | govFlt | govImax | cost | worst_ring_decay | worst_ring_decay_at |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 10 | 0 | 0 | 1 | 100 | 519 | 0.243 | step_c/light |
| 8 | 0 | 0 | 2 | 100 | 535 | 0.219 | step_c/light |
| 6 | 0 | 0 | 3 | 100 | 596 | 0.216 | step_c/light |
| 5 | 0 | 0 | 4 | 100 | 664 | 0.208 | step_c/light |
