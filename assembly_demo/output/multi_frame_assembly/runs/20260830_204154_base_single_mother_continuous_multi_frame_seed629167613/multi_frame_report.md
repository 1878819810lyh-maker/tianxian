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
- alternating frame/Stewart assembly: `on`
- Stewart model URDF: `/home/lyh/my_project/my_project/Stewart_URDF_one_third/stewart_platform_fixed_one_third.urdf`
- Stewart mesh source: `/home/lyh/my_project/my_project/Stewart_URDF_one_third/meshes/stewart_platform.stl`
- Stewart STL scene scale: `0.125`
- Stewart CAD mesh loading: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260830_204154_base_single_mother_continuous_multi_frame_seed629167613/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260830_204154_base_single_mother_continuous_multi_frame_seed629167613/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260830_204154_base_single_mother_continuous_multi_frame_seed629167613/multi_frame_metrics.png`

## Ordered Assembly Steps

| order | part | step id | path plan | IK status | selected arm | grasp constraint | pickup offset xyz (m) | robot-static clearance (m) | payload-static clearance (m) | robot-active-payload clearance (m) | contact mean (m) | final alignment (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | frame | upper_left_frame | straight | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.719581 | 0.286112 | 0.037765 | 0.178805 | 0.000004 | 0.000776 |
| 2 | stewart | upper_left_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.035632 | 0.001824 | 0.001470 | 0.123021 | 0.005662 | 0.001082 |
| 3 | frame | center_frame | rrt_connect | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.389901 | 0.122745 | 0.041400 | 0.169035 | 0.000004 | 0.001327 |
| 4 | stewart | center_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.034662 | 0.002577 | 0.000596 | 0.123214 | 0.005783 | 0.002114 |
| 5 | frame | lower_right_frame | straight | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.383106 | 0.151257 | 0.000627 | 0.162788 | 0.000004 | 0.000889 |
| 6 | stewart | lower_right_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.035421 | 0.003708 | 0.002694 | 0.116153 | 0.005255 | 0.001782 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
- With `--include-stewart`, every frame insert is followed by a single-arm grasp of an existing Stewart strut and a placement on that frame's top hexagon center.
- `final alignment` is frame docking endpoint error for frame rows and top-center XY error for Stewart rows.
- Stewart geometry is unchanged. Transport uses a validated grasp point on an existing strut after finger closure; the temporary platform rigid body permits x/y/z/yaw and remains level.
