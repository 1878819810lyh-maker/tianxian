# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `single_mother` (single mother frame with three different interface stations)
- control mode: `perception_rl`
- policy type: `ppo`
- policy path: `assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- RRT-Connect transfer planning: `on`
- shortcut post-processing: `on`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260728_153020_base_single_mother_continuous_multi_frame_seed1799101779/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260728_153020_base_single_mother_continuous_multi_frame_seed1799101779/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260728_153020_base_single_mother_continuous_multi_frame_seed1799101779/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | path plan | IK status | selected arm | pickup offset xyz (m) | min static clearance (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | straight | ok | arm4 | (0.026, -0.018, 0.000) | -0.016360 | 0.016725 | 0.002868 | 0.000004 | 0.000428 |
| 2 | center_frame | rrt_connect | ok | arm4 | (0.026, -0.018, 0.000) | -0.039227 | 0.016953 | 0.002820 | 0.000004 | 0.001031 |
| 3 | lower_right_frame | straight | ok | arm2 | (0.026, -0.018, 0.000) | -0.009595 | 0.016002 | 0.001873 | 0.000004 | 0.001171 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
