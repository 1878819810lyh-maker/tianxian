# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_152257_random_seed1018032422`
- mode: `random`
- carried-frame center offset xyz: `(-0.0231, -0.1635, -0.1365) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.223329 | 0.216137 | 0.242718 | 0.241765 | 0.000004 | - | - |
| perception_rl | ok | 0.000613 | 0.016511 | 0.001614 | 0.055638 | 0.052336 | 0.000004 | 0.001065 | 0.214832 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_152257_random_seed1018032422/comparison_metrics.png`
