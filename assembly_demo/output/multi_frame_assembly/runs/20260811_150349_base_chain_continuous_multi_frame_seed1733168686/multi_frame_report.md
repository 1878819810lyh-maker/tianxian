# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `chain` (chain topology: frame 1 docks to the mother frame, frame 2 docks to frame 1, frame 3 docks to frame 2)
- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- RRT-Connect transfer planning: `on (automatic for Stewart)`
- shortcut post-processing: `off`
- alternating frame/Stewart assembly: `on`
- Stewart STL scene scale: `0.36`
- Stewart CAD mesh loading: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260811_150349_base_chain_continuous_multi_frame_seed1733168686/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260811_150349_base_chain_continuous_multi_frame_seed1733168686/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260811_150349_base_chain_continuous_multi_frame_seed1733168686/multi_frame_metrics.png`

## Ordered Assembly Steps

| order | part | step id | path plan | IK status | selected arm | grasp constraint | pickup offset xyz (m) | min robot clearance (m) | min payload clearance (m) | contact mean (m) | final alignment (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | frame | upper_left_frame | straight | ok | arm4 | n/a | (0.026, -0.018, 0.000) | 0.103079 | 0.324594 | 0.113543 | 0.000004 | 0.000959 |
| 2 | stewart | upper_left_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.030599 | 0.498964 | 0.081241 | 0.013792 | 0.000684 |
| 3 | frame | center_frame | straight | ok | arm4 | n/a | (0.026, -0.018, 0.000) | 0.131225 | 0.323534 | 0.120185 | 0.000004 | 0.001600 |
| 4 | stewart | center_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.029067 | 0.238422 | 0.082023 | 0.007595 | 0.001495 |
| 5 | frame | lower_right_frame | straight | ok | arm4 | n/a | (0.026, -0.018, 0.000) | 0.161251 | 0.322653 | 0.116567 | 0.000004 | 0.001632 |
| 6 | stewart | lower_right_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.034623 | 0.232038 | 0.080945 | 0.004700 | 0.001046 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
- With `--include-stewart`, every frame insert is followed by a single-arm grasp of an existing Stewart strut and a placement on that frame's top hexagon center.
- `final alignment` is frame docking endpoint error for frame rows and top-center XY error for Stewart rows.
- Stewart geometry is unchanged. Transport uses a validated grasp point on an existing strut after finger closure; the temporary platform rigid body permits x/y/z/yaw and remains level.
