# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_183603_random_seed2125103532`
- mode: `random`
- carried-frame center offset xyz: `(-0.2342, 0.1073, 0.1432) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.287927 | 0.272643 | 0.294340 | 0.276530 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.085701 | 0.077651 | 0.105783 | 0.103592 | 0.000004 | 0.000391 | 0.294875 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_183603_random_seed2125103532/comparison_metrics.png`
