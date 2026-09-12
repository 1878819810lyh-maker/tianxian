# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_182458_random_seed332893845`
- mode: `random`
- carried-frame center offset xyz: `(-0.0641, 0.0257, 0.0127) m`

## Videos


## Metrics

| mode | status | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.071276 | 0.068720 | 0.078709 | 0.085758 | 0.000004 | - | - |
| perception_rl | ok | 0.017396 | 0.003309 | 0.054233 | 0.052148 | 0.000004 | 0.001400 | 0.069749 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_182458_random_seed332893845/comparison_metrics.png`
