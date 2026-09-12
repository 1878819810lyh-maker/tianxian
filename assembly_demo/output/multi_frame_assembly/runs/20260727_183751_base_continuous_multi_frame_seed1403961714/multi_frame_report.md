# Continuous Multi-Frame Assembly Report

## Setup

- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260727_183751_base_continuous_multi_frame_seed1403961714/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260727_183751_base_continuous_multi_frame_seed1403961714/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260727_183751_base_continuous_multi_frame_seed1403961714/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | IK status | selected arm | pickup offset xyz (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | ok | arm2 | (0.026, -0.018, 0.000) | 0.016576 | 0.002478 | 0.000004 | 0.000892 |
| 2 | center_frame | ok | arm4 | (0.026, -0.018, 0.000) | 0.017509 | 0.003446 | 0.000004 | 0.001255 |
| 3 | lower_right_frame | ok | arm4 | (0.026, -0.018, 0.000) | 0.015640 | 0.001400 | 0.000004 | 0.001560 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- The three child hex frames are processed by id order and inserted into different interfaces on that same mother frame.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- Previous inserts remain visible at their installed target pose while the next child frame is grasped.
