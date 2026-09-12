# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260727_175543_random_seed1781168682`
- mode: `random`
- carried-frame center offset xyz: `(0.0551, 0.2691, 0.0085) m`
- part kind: `frame`
- assembly step: `frame_dock`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.278317 | 0.273247 | 0.292012 | 0.295585 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.194916 | 0.214036 | 0.213972 | 0.214123 | 0.214134 | 0.000004 | 0.001087 | 0.274252 |

Chart: `assembly_demo/output/comparison_report/runs/20260727_175543_random_seed1781168682/comparison_metrics.png`
