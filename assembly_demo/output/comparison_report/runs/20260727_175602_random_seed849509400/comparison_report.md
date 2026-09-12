# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260727_175602_random_seed849509400`
- mode: `random`
- carried-frame center offset xyz: `(-0.2032, 0.2416, 0.1042) m`
- part kind: `frame`
- assembly step: `frame_dock`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.329636 | 0.325484 | 0.331704 | 0.329387 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.269685 | 0.184660 | 0.177567 | 0.199267 | 0.192739 | 0.000004 | 0.001173 | 0.333061 |

Chart: `assembly_demo/output/comparison_report/runs/20260727_175602_random_seed849509400/comparison_metrics.png`
