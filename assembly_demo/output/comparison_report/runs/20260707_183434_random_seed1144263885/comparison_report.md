# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_183434_random_seed1144263885`
- mode: `random`
- carried-frame center offset xyz: `(0.0374, 0.1673, -0.0767) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.197558 | 0.186831 | 0.225517 | 0.226458 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.077192 | 0.069831 | 0.095547 | 0.094947 | 0.000004 | 0.001599 | 0.188009 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_183434_random_seed1144263885/comparison_metrics.png`
