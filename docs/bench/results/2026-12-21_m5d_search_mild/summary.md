# M5d gain search

52 grid candidates, 32 feasible; 47 refinement evaluations; 1052 harness cases. Limits: ring_decay 0.25, tail_over_rpm 200, noload_p2p_rpm 20.

## Final candidates, limits over the whole robustness box

| name | govKp | govKi | govKd | govFlt | govImax | feasible | cost | cost_road_a | cost_road_b | cost_road_c | worst_ring_decay | worst_ring_decay_at | worst_tail_over_rpm | worst_noload_p2p_rpm | baler_cost | baler_stroke_p2p_rpm | baler_model_stroke_p2p_rpm | baler_droop_rpm | neutral_load_min_rpm | neutral_load_max_rpm | neutral_stroke_period_s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| #1 | 9 | 0 | 0 | 3 | 100 | True | 475 | 184 | 141 | 150 | 0.239 | step_c/box_J0.85_tau45_rptdelay10 | 92.2 | 0.5 | 196 | 262 | 246 | 115 | 1.94e+03 | 2.37e+03 | 0.499 |
| #2 | 7 | 0 | 0 | 4 | 100 | True | 504 | 231 | 142 | 131 | 0.233 | step_c/box_J0.85_tau45_rptdelay10 | 144 | 0.5 | 214 | 235 | 223 | 147 | 1.83e+03 | 2.46e+03 | 0.699 |
| #3 | 10.8 | 0 | 0 | 2 | 100 | True | 506 | 160 | 158 | 188 | 0.209 | step_c/box_J0.85_tau45_rptdelay10 | 61 | 0.5 | 176 | 239 | 218 | 96 | 2.02e+03 | 2.31e+03 | 0.388 |
| tractor today | 11 | 0 | 0 | 4 | 100 | False | 383 | 150 | 114 | 120 | 0.577 | step_c/box_J0.85_tau45_rptdelay10 | 179 | 1 | 185 | 273 | 261 | 94.2 | 1.84e+03 | 2.48e+03 | 0.699 |

## Best feasible grid candidates

| govKp | govKi | govKd | govFlt | govImax | cost | cost_road_a | cost_road_b | cost_road_c | worst_ring_decay | worst_ring_decay_at | worst_tail_over_rpm | worst_noload_p2p_rpm |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 9 | 0 | 0 | 3 | 100 | 475 | 184 | 141 | 150 | 0.239 | step_c/light | 92.2 | 0.5 |
| 8 | 0 | 0 | 3 | 100 | 500 | 205 | 146 | 148 | 0.219 | step_c/light | 78.8 | 0.5 |
| 7 | 0 | 0 | 4 | 100 | 504 | 231 | 142 | 131 | 0.233 | step_c/light | 144 | 0.5 |
| 11 | 0 | 0 | 2 | 100 | 506 | 157 | 159 | 191 | 0.211 | step_c/light | 63.5 | 1 |
| 10 | 0 | 0 | 2 | 100 | 507 | 171 | 157 | 180 | 0.202 | step_c/light | 54 | 0.5 |
| 11 | 0 | 0 | 1 | 100 | 516 | 160 | 167 | 189 | 0.133 | step_c/light | 33.8 | 1 |
| 9 | 0 | 0 | 2 | 100 | 517 | 187 | 158 | 172 | 0.144 | step_c/light | 42.2 | 0.5 |
| 12 | 0 | 0 | 1 | 100 | 517 | 149 | 171 | 196 | 0.183 | step_c/light | 41.8 | 0.5 |
| 10 | 0 | 0 | 1 | 100 | 519 | 173 | 165 | 181 | 0.117 | step_c/light | 23.8 | 0.5 |
| 9 | 0 | 0 | 1 | 100 | 529 | 190 | 164 | 175 | 0.0734 | step_c/light | 12 | 0.5 |
| 14 | 0 | 0 | 1 | 100 | 533 | 134 | 182 | 218 | 0.228 | step_c/light | 54.7 | 0.5 |
| 8 | 0 | 0 | 2 | 100 | 535 | 208 | 161 | 167 | 0.107 | step_c/light | 27.3 | 0.5 |
| 7 | 0 | 0 | 3 | 100 | 539 | 233 | 155 | 151 | 0.145 | step_c/light | 61.5 | 0.5 |
| 8 | 0 | 0 | 1 | 100 | 549 | 210 | 167 | 171 | 0 | step_a/nominal | -2.66 | 0.5 |
| 7 | 0 | 0 | 2 | 100 | 568 | 235 | 167 | 165 | 0.0572 | step_c/light | 8 | 0.5 |

## Best feasible per govFlt and govKi (grid)

| govKp | govKi | govKd | govFlt | govImax | cost | cost_road_a | cost_road_b | cost_road_c | worst_ring_decay |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 11 | 0 | 0 | 1 | 100 | 516 | 160 | 167 | 189 | 0.133 |
| 11 | 0 | 0 | 2 | 100 | 506 | 157 | 159 | 191 | 0.211 |
| 9 | 0 | 0 | 3 | 100 | 475 | 184 | 141 | 150 | 0.239 |
| 7 | 0 | 0 | 4 | 100 | 504 | 231 | 142 | 131 | 0.233 |

## Highest feasible govKp per govFlt (govKi 0, govKd 0)

| govKp | govKi | govKd | govFlt | govImax | cost | worst_ring_decay | worst_ring_decay_at |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 14 | 0 | 0 | 1 | 100 | 533 | 0.228 | step_c/light |
| 11 | 0 | 0 | 2 | 100 | 506 | 0.211 | step_c/light |
| 9 | 0 | 0 | 3 | 100 | 475 | 0.239 | step_c/light |
| 7 | 0 | 0 | 4 | 100 | 504 | 0.233 | step_c/light |
