# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_182951_random_seed1615370212`
- mode: `random`
- carried-frame center offset xyz: `(-0.2202, -0.0387, 0.1123) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.242519 | 0.222973 | 0.250658 | 0.225792 | 0.000004 | - | - |
| perception_rl | ok | 0.017093 | 0.003582 | 0.052664 | 0.050998 | 0.000004 | 0.000930 | 0.250315 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_182951_random_seed1615370212/comparison_metrics.png`
