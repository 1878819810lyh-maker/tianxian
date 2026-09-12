# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_171228_random_seed1027359479`
- mode: `random`
- carried-frame center offset xyz: `(0.1765, -0.0086, -0.0392) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.189058 | 0.181512 | 0.209603 | 0.211868 | 0.000004 | - | - |
| perception_rl | ok | 0.002334 | 0.016536 | 0.001842 | 0.053774 | 0.051224 | 0.000004 | 0.001598 | 0.180392 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_171228_random_seed1027359479/comparison_metrics.png`
