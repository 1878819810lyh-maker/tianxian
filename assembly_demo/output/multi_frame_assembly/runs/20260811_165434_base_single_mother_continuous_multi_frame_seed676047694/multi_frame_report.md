# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `single_mother` (single mother frame with three different interface stations)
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
- Stewart STL scene scale: `0.3333333333333333`
- Stewart CAD mesh loading: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260811_165434_base_single_mother_continuous_multi_frame_seed676047694/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260811_165434_base_single_mother_continuous_multi_frame_seed676047694/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260811_165434_base_single_mother_continuous_multi_frame_seed676047694/multi_frame_metrics.png`

## Ordered Assembly Steps

| order | part | step id | path plan | IK status | selected arm | grasp constraint | pickup offset xyz (m) | min robot clearance (m) | min payload clearance (m) | contact mean (m) | final alignment (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | frame | upper_left_frame | straight | ok | arm4 | n/a | (0.026, -0.018, 0.000) | 0.102187 | 0.324632 | 0.112636 | 0.000004 | 0.001001 |
| 2 | stewart | upper_left_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.003631 | 0.534241 | 0.082981 | 0.002817 | 0.000896 |
| 3 | frame | center_frame | rrt_connect | ok | arm4 | n/a | (0.026, -0.018, 0.000) | 0.114500 | 0.083908 | 0.131062 | 0.000004 | 0.001857 |
| 4 | stewart | center_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.034623 | 0.108787 | 0.081486 | 0.006408 | 0.000565 |
| 5 | frame | lower_right_frame | straight | ok | arm2 | n/a | (0.026, -0.018, 0.000) | 0.126298 | 0.094740 | 0.131991 | 0.000004 | 0.001740 |
| 6 | stewart | lower_right_frame_stewart | straight_plus_guarded_final_approach | ok | arm2 | yes | (0.026, -0.018, 0.000) | 0.014962 | 0.197013 | 0.083012 | 0.011383 | 0.001183 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
- With `--include-stewart`, every frame insert is followed by a single-arm grasp of an existing Stewart strut and a placement on that frame's top hexagon center.
- `final alignment` is frame docking endpoint error for frame rows and top-center XY error for Stewart rows.
- Stewart geometry is unchanged. Transport uses a validated grasp point on an existing strut after finger closure; the temporary platform rigid body permits x/y/z/yaw and remains level.
