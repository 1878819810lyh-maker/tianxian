# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `single_mother` (single mother frame with three different interface stations)
- control mode: `perception_rl`
- policy type: `ppo`
- policy path: `assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- RRT-Connect transfer planning: `off`
- shortcut post-processing: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260728_153459_base_single_mother_continuous_multi_frame_seed1319999530/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260728_153459_base_single_mother_continuous_multi_frame_seed1319999530/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260728_153459_base_single_mother_continuous_multi_frame_seed1319999530/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | path plan | IK status | selected arm | pickup offset xyz (m) | min static clearance (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | direct_unplanned | ok | arm4 | (0.026, -0.018, 0.000) | -0.016360 | 0.017573 | 0.003741 | 0.000004 | 0.000962 |
| 2 | center_frame | direct_unplanned | ok | arm4 | (0.026, -0.018, 0.000) | -0.115842 | 0.039528 | 0.031619 | 0.000004 | 0.001533 |
| 3 | lower_right_frame | direct_unplanned | ok | arm2 | (0.026, -0.018, 0.000) | -0.009595 | 0.015179 | 0.001809 | 0.000004 | 0.001013 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
