# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_184812_base_seed907106776`
- mode: `base`
- carried-frame center offset xyz: `(0.0260, -0.0180, 0.0000) m`

## Videos

- `open_loop`: `assembly_demo/output/comparison_report/runs/20260707_184812_base_seed907106776/open_loop_demo.mp4`
- `perception_rl`: `assembly_demo/output/comparison_report/runs/20260707_184812_base_seed907106776/perception_rl_demo.mp4`

## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.038557 | 0.031779 | 0.061534 | 0.065164 | 0.000004 | - | - |
| perception_rl | ok | 0.002281 | 0.017097 | 0.003047 | 0.055436 | 0.053671 | 0.000004 | 0.001606 | 0.032656 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_184812_base_seed907106776/comparison_metrics.png`
