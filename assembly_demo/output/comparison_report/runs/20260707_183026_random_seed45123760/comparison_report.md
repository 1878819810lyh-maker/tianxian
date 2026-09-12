# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_183026_random_seed45123760`
- mode: `random`
- carried-frame center offset xyz: `(-0.0985, -0.0484, 0.0448) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.112568 | 0.098125 | 0.119406 | 0.104507 | 0.000004 | - | - |
| perception_rl | ok | 0.017110 | 0.003294 | 0.054180 | 0.052375 | 0.000004 | 0.001362 | 0.118333 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_183026_random_seed45123760/comparison_metrics.png`
