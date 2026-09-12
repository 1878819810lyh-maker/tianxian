# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `chain` (chain topology: frame 1 docks to the mother frame, frame 2 docks to frame 1, frame 3 docks to frame 2)
- control mode: `perception_rl`
- policy type: `ppo`
- policy path: `assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- RRT-Connect transfer planning: `off`
- shortcut post-processing: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260728_183257_base_chain_continuous_multi_frame_seed155465049/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260728_183257_base_chain_continuous_multi_frame_seed155465049/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260728_183257_base_chain_continuous_multi_frame_seed155465049/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | path plan | IK status | selected arm | pickup offset xyz (m) | min static clearance (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | direct_unplanned | ok | arm4 | (0.026, -0.018, 0.000) | -0.016360 | 0.016945 | 0.002408 | 0.000004 | 0.001267 |
| 2 | center_frame | direct_unplanned | ok | arm4 | (0.026, -0.018, 0.000) | 0.007663 | 0.017210 | 0.004367 | 0.000004 | 0.001754 |
| 3 | lower_right_frame | direct_unplanned | ok | arm4 | (0.026, -0.018, 0.000) | 0.037516 | 0.016813 | 0.002007 | 0.000004 | 0.000971 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
