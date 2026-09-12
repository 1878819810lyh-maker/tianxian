# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_185708_random_seed1419513122`
- mode: `random`
- carried-frame center offset xyz: `(-0.1961, -0.0780, 0.0650) m`

## Videos

- `open_loop`: `assembly_demo/output/comparison_report/runs/20260707_185708_random_seed1419513122/open_loop_demo.mp4`
- `perception_rl`: `assembly_demo/output/comparison_report/runs/20260707_185708_random_seed1419513122/perception_rl_demo.mp4`

## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.215210 | 0.200178 | 0.221744 | 0.202740 | 0.000004 | - | - |
| perception_rl | ok | 0.006816 | 0.016047 | 0.002875 | 0.051560 | 0.050210 | 0.000004 | 0.001309 | 0.220669 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_185708_random_seed1419513122/comparison_metrics.png`
