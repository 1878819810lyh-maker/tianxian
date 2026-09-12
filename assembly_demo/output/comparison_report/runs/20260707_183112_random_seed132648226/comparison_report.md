# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_183112_random_seed132648226`
- mode: `random`
- carried-frame center offset xyz: `(-0.1505, -0.0477, 0.0741) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.167265 | 0.149163 | 0.175084 | 0.153212 | 0.000004 | - | - |
| perception_rl | ok | 0.016811 | 0.002513 | 0.054102 | 0.051986 | 0.000004 | 0.001223 | 0.174086 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_183112_random_seed132648226/comparison_metrics.png`
