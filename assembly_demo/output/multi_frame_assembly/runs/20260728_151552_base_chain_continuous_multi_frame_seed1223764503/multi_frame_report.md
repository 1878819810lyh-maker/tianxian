# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `chain` (chain topology: frame 1 docks to the mother frame, frame 2 docks to frame 1, frame 3 docks to frame 2)
- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260728_151552_base_chain_continuous_multi_frame_seed1223764503/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260728_151552_base_chain_continuous_multi_frame_seed1223764503/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260728_151552_base_chain_continuous_multi_frame_seed1223764503/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | path plan | IK status | selected arm | pickup offset xyz (m) | min static clearance (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | straight | ok | arm4 | (0.026, -0.018, 0.000) | -0.016601 | 0.022503 | 0.012226 | 0.000004 | 0.001441 |
| 2 | center_frame | straight | ok | arm4 | (0.026, -0.018, 0.000) | 0.007656 | 0.016093 | 0.002432 | 0.000004 | 0.000885 |
| 3 | lower_right_frame | straight | ok | arm4 | (0.026, -0.018, 0.000) | 0.037647 | 0.015935 | 0.002066 | 0.000004 | 0.000922 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
