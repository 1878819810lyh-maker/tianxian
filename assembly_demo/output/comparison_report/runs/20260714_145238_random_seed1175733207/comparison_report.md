# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_145238_random_seed1175733207`
- mode: `random`
- carried-frame center offset xyz: `(-0.2164, -0.0804, 0.1220) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.251202 | 0.226968 | 0.261059 | 0.228594 | 0.000004 | - | - |
| perception_rl | ok | 0.007220 | 0.016294 | 0.003201 | 0.049232 | 0.046882 | 0.000004 | 0.000770 | 0.261448 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_145238_random_seed1175733207/comparison_metrics.png`
