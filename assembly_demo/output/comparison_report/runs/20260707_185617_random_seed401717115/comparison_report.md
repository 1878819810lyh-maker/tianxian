# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260707_185617_random_seed401717115`
- mode: `random`
- carried-frame center offset xyz: `(0.2011, 0.2685, -0.0440) m`

## Videos

- `open_loop`: `assembly_demo/output/comparison_report/runs/20260707_185617_random_seed401717115/open_loop_demo.mp4`
- `perception_rl`: `assembly_demo/output/comparison_report/runs/20260707_185617_random_seed401717115/perception_rl_demo.mp4`

## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.344086 | 0.336870 | 0.362943 | 0.365435 | 0.000004 | - | - |
| perception_rl | 未进入机械臂工作空间，机械臂未到位 | 0.245559 | 0.235588 | 0.235041 | 0.235842 | 0.235014 | 0.000004 | 0.000693 | 0.338174 |

Chart: `assembly_demo/output/comparison_report/runs/20260707_185617_random_seed401717115/comparison_metrics.png`
