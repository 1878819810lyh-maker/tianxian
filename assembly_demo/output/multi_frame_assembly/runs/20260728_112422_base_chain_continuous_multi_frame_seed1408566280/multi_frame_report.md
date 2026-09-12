# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `chain` (chain topology: frame 1 docks to the mother frame, frame 2 docks to frame 1, frame 3 docks to frame 2)
- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260728_112422_base_chain_continuous_multi_frame_seed1408566280/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260728_112422_base_chain_continuous_multi_frame_seed1408566280/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260728_112422_base_chain_continuous_multi_frame_seed1408566280/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame id | IK status | selected arm | pickup offset xyz (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| 1 | upper_left_frame | ok | arm4 | (0.026, -0.018, 0.000) | 0.016372 | 0.001636 | 0.000000 | 0.001671 |
| 2 | center_frame | ok | arm4 | (0.026, -0.018, 0.000) | 0.016724 | 0.003264 | 0.000000 | 0.001283 |
| 3 | lower_right_frame | ok | arm2 | (0.026, -0.018, 0.000) | 0.016747 | 0.003123 | 0.000000 | 0.000751 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
