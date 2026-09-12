# Continuous Multi-Frame Assembly Report

## Setup

- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260728_102823_base_continuous_multi_frame_seed906093789/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260728_102823_base_continuous_multi_frame_seed906093789/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260728_102823_base_continuous_multi_frame_seed906093789/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | IK status | selected arm | pickup offset xyz (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | ok | arm2 | (0.026, -0.018, 0.000) | 0.016198 | 0.002107 | 0.000004 | 0.001790 |
| 2 | center_frame | ok | arm4 | (0.026, -0.018, 0.000) | 0.017420 | 0.002946 | 0.000004 | 0.000888 |
| 3 | lower_right_frame | ok | arm4 | (0.026, -0.018, 0.000) | 0.016897 | 0.001768 | 0.000004 | 0.001119 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- The three child hex frames are processed by id order and inserted into different interfaces on that same mother frame.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- Previous inserts remain visible at their installed target pose while the next child frame is grasped.
