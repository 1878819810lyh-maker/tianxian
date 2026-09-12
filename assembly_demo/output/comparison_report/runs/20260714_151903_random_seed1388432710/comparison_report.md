# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_151903_random_seed1388432710`
- mode: `random`
- carried-frame center offset xyz: `(0.2561, 0.2091, 0.1406) m`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.356922 | 0.355709 | 0.357706 | 0.361015 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.330496 | 0.270690 | 0.270283 | 0.270896 | 0.270250 | 0.000004 | 0.001416 | 0.358024 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_151903_random_seed1388432710/comparison_metrics.png`
