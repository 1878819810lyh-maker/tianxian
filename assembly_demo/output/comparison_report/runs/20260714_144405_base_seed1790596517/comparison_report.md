# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_144405_base_seed1790596517`
- mode: `base`
- carried-frame center offset xyz: `(0.0260, -0.0180, 0.0000) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.040409 | 0.032865 | 0.064637 | 0.067901 | 0.000004 | - | - |
| perception_rl | ok | 0.002216 | 0.014607 | 0.002433 | 0.046059 | 0.044375 | 0.000004 | 0.001154 | 0.031657 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_144405_base_seed1790596517/comparison_metrics.png`
