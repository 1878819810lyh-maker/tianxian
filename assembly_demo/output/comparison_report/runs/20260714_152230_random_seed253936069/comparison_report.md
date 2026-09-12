# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_152230_random_seed253936069`
- mode: `random`
- carried-frame center offset xyz: `(-0.2552, 0.2717, 0.0365) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.372451 | 0.371499 | 0.373043 | 0.374292 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.085378 | 0.111907 | 0.107317 | 0.119742 | 0.115932 | 0.000004 | 0.000968 | 0.373981 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_152230_random_seed253936069/comparison_metrics.png`
