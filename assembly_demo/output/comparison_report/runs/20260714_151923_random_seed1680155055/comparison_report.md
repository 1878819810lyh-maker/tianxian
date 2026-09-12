# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_151923_random_seed1680155055`
- mode: `random`
- carried-frame center offset xyz: `(0.2472, -0.0953, 0.0165) m`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.266073 | 0.265107 | 0.269794 | 0.272795 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.137667 | 0.195927 | 0.188763 | 0.214740 | 0.213728 | 0.000004 | 0.000707 | 0.265003 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_151923_random_seed1680155055/comparison_metrics.png`
