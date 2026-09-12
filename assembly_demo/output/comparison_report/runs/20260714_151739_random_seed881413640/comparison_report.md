# Open-loop vs Perception/RL Comparison

## Run Setup

- run directory: `assembly_demo/output/comparison_report/runs/20260714_151739_random_seed881413640`
- mode: `random`
- carried-frame center offset xyz: `(0.1024, -0.0549, 0.0563) m`
- residual policy: `ppo`
- grasp mode: `dual`
- selected single arm: ``

## Videos


## Metrics

| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| open_loop | ok | 0.002265 | 0.124748 | 0.117635 | 0.128642 | 0.125042 | 0.000004 | - | - |
| perception_rl | ok | 0.002831 | 0.017495 | 0.003076 | 0.055241 | 0.053052 | 0.000004 | 0.000704 | 0.128941 |

Chart: `assembly_demo/output/comparison_report/runs/20260714_151739_random_seed881413640/comparison_metrics.png`
