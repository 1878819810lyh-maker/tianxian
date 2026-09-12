# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_190050_random_seed461142258`
- mode: `random`
- carried-frame center offset xyz: `(0.0829, -0.2469, 0.0106) m`

## Videos

- `open_loop`: `assembly_demo/output/comparison_report/runs/20260707_190050_random_seed461142258/open_loop_demo.mp4`
- `perception_rl`: `assembly_demo/output/comparison_report/runs/20260707_190050_random_seed461142258/perception_rl_demo.mp4`

## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.259137 | 0.254136 | 0.261722 | 0.255746 | 0.000004 | - | - |
| perception_rl | ok | 0.002291 | 0.017188 | 0.002867 | 0.055947 | 0.054169 | 0.000004 | 0.001127 | 0.259723 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_190050_random_seed461142258/comparison_metrics.png`
