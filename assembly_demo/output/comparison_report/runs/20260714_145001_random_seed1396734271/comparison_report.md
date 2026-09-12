# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_145001_random_seed1396734271`
- mode: `random`
- carried-frame center offset xyz: `(0.1179, 0.2095, -0.1035) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.271192 | 0.260649 | 0.298475 | 0.299460 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.135176 | 0.147495 | 0.144786 | 0.150928 | 0.149458 | 0.000004 | 0.001171 | 0.261861 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_145001_random_seed1396734271/comparison_metrics.png`
