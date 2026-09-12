# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_152122_random_seed735454359`
- mode: `random`
- carried-frame center offset xyz: `(0.1353, -0.1843, -0.1475) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.281878 | 0.273918 | 0.302939 | 0.302525 | 0.000004 | - | - |
| perception_rl | ok | 0.000589 | 0.016966 | 0.002548 | 0.055427 | 0.053771 | 0.000004 | 0.000552 | 0.272529 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_152122_random_seed735454359/comparison_metrics.png`
