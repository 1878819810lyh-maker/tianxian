# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_182656_random_seed263015687`
- mode: `random`
- carried-frame center offset xyz: `(-0.0711, -0.0018, -0.0017) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.073961 | 0.071309 | 0.083629 | 0.089089 | 0.000004 | - | - |
| perception_rl | ok | 0.016212 | 0.001962 | 0.053571 | 0.051494 | 0.000004 | 0.001028 | 0.070338 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_182656_random_seed263015687/comparison_metrics.png`
