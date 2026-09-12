# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_152040_random_seed1490694504`
- mode: `random`
- carried-frame center offset xyz: `(-0.0916, -0.2015, 0.0219) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.219322 | 0.209280 | 0.224003 | 0.210891 | 0.000004 | - | - |
| perception_rl | ok | 0.002525 | 0.016487 | 0.002373 | 0.054833 | 0.053143 | 0.000004 | 0.001380 | 0.221823 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_152040_random_seed1490694504/comparison_metrics.png`
