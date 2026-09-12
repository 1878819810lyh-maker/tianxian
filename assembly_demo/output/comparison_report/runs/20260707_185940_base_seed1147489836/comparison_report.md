# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_185940_base_seed1147489836`
- mode: `base`
- carried-frame center offset xyz: `(0.0260, -0.0180, 0.0000) m`

## Videos

- `open_loop`: `assembly_demo/output/comparison_report/runs/20260707_185940_base_seed1147489836/open_loop_demo.mp4`
- `perception_rl`: `assembly_demo/output/comparison_report/runs/20260707_185940_base_seed1147489836/perception_rl_demo.mp4`

## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.038557 | 0.031779 | 0.061534 | 0.065164 | 0.000004 | - | - |
| perception_rl | ok | 0.002264 | 0.016208 | 0.001346 | 0.055510 | 0.053359 | 0.000004 | 0.001246 | 0.031049 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_185940_base_seed1147489836/comparison_metrics.png`
