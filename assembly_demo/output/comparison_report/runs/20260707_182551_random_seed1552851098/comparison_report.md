# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_182551_random_seed1552851098`
- mode: `random`
- carried-frame center offset xyz: `(-0.0309, 0.0323, -0.0305) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.065654 | 0.054315 | 0.096370 | 0.096413 | 0.000004 | - | - |
| perception_rl | ok | 0.016133 | 0.001887 | 0.053645 | 0.051474 | 0.000004 | 0.000548 | 0.053956 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_182551_random_seed1552851098/comparison_metrics.png`
