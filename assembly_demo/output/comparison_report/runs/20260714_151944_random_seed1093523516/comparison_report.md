# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_151944_random_seed1093523516`
- mode: `random`
- carried-frame center offset xyz: `(0.0660, -0.1197, -0.0402) m`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.147104 | 0.143430 | 0.158598 | 0.160588 | 0.000004 | - | - |
| perception_rl | ok | 0.001838 | 0.015724 | 0.002130 | 0.052114 | 0.050387 | 0.000004 | 0.001145 | 0.142543 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_151944_random_seed1093523516/comparison_metrics.png`
