# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_172324_random_seed101309791`
- mode: `random`
- carried-frame center offset xyz: `(0.0439, -0.0859, -0.1312) m`
- residual policy: `ppo`
- grasp mode: `single_auto`
- selected single arm: `arm2`

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.176005 | 0.164677 | 0.205570 | 0.204064 | 0.000004 | - | - |
| perception_rl | ok | 0.000696 | 0.016439 | 0.001110 | 0.056933 | 0.054715 | 0.000004 | 0.000940 | 0.162282 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_172324_random_seed101309791/comparison_metrics.png`
