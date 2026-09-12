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
- Stewart model URDF: `/home/lyh/my_project/my_project/Stewart_URDF_one_third/stewart_platform_fixed_one_third.urdf`
- Stewart mesh source: `/home/lyh/my_project/my_project/Stewart_URDF_one_third/meshes/stewart_platform.stl`
- Stewart STL scene scale: `0.125`
- Stewart CAD mesh loading: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260830_204518_base_chain_continuous_multi_frame_seed907390323/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260830_204518_base_chain_continuous_multi_frame_seed907390323/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260830_204518_base_chain_continuous_multi_frame_seed907390323/multi_frame_metrics.png`

## Ordered Assembly Steps

| order | part | step id | path plan | IK status | selected arm | grasp constraint | pickup offset xyz (m) | robot-static clearance (m) | payload-static clearance (m) | robot-active-payload clearance (m) | contact mean (m) | final alignment (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | frame | upper_left_frame | straight | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.380939 | 0.153000 | 0.037765 | 0.167929 | 0.000004 | 0.001335 |
| 2 | stewart | upper_left_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.035456 | 0.001992 | 0.001654 | 0.122387 | 0.005462 | 0.000807 |
| 3 | frame | center_frame | straight | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.389901 | 0.153454 | 0.041400 | 0.167066 | 0.000004 | 0.001914 |
| 4 | stewart | center_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.036057 | 0.002728 | 0.001127 | 0.120821 | 0.005460 | 0.001495 |
| 5 | frame | lower_right_frame | straight | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.387742 | 0.266587 | 0.004811 | 0.156242 | 0.000004 | 0.000619 |
| 6 | stewart | lower_right_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.035373 | 0.003715 | 0.002329 | 0.120063 | 0.005199 | 0.001141 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
- With `--include-stewart`, every frame insert is followed by a single-arm grasp of an existing Stewart strut and a placement on that frame's top hexagon center.
- `final alignment` is frame docking endpoint error for frame rows and top-center XY error for Stewart rows.
- Stewart geometry is unchanged. Transport uses a validated grasp point on an existing strut after finger closure; the temporary platform rigid body permits x/y/z/yaw and remains level.
