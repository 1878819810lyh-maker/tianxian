# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260727_175619_random_seed1136191159`
- mode: `random`
- carried-frame center offset xyz: `(-0.1275, -0.2164, 0.0247) m`
- part kind: `frame`
- assembly step: `frame_dock`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.248913 | 0.237873 | 0.253899 | 0.238953 | 0.000004 | - | - |
| perception_rl | ok | 0.002914 | 0.017013 | 0.003294 | 0.053926 | 0.052331 | 0.000004 | 0.000973 | 0.251571 |

Chart: `assembly_demo/output/comparison_report/runs/20260727_175619_random_seed1136191159/comparison_metrics.png`
