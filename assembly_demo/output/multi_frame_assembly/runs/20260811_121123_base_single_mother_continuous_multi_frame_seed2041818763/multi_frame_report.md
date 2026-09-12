# Continuous Multi-Frame Assembly Report

## Setup

- assembly topology: `single_mother` (single mother frame with three different interface stations)
- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- RRT-Connect transfer planning: `off`
- shortcut post-processing: `off`
- alternating frame/Stewart assembly: `on`
- Stewart STL scene scale: `0.36`
- Stewart CAD mesh loading: `off`
- random/base mode: `base`
- continuous trajectory: `assembly_demo/output/multi_frame_assembly/runs/20260811_121123_base_single_mother_continuous_multi_frame_seed2041818763/multi_frame_trajectory.csv`
- summary json: `assembly_demo/output/multi_frame_assembly/runs/20260811_121123_base_single_mother_continuous_multi_frame_seed2041818763/multi_frame_summary.json`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260811_121123_base_single_mother_continuous_multi_frame_seed2041818763/multi_frame_metrics.png`

## Ordered Assembly Steps

| order | part | step id | path plan | IK status | selected arm | grasp constraint | pickup offset xyz (m) | min static clearance (m) | contact mean (m) | final alignment (m) | RL/PBVS residual (m) |
| ---: | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| 1 | frame | upper_left_frame | direct_unplanned | ok | arm4 | n/a | (0.026, -0.018, 0.000) | -0.016360 | 0.017299 | 0.000004 | 0.001697 |
| 2 | stewart | upper_left_frame_stewart | direct_unplanned | ok | arm2 | yes | (0.026, -0.018, 0.000) | -0.115164 | 0.016096 | 0.004090 | 0.000955 |
| 3 | frame | center_frame | direct_unplanned | ok | arm4 | n/a | (0.026, -0.018, 0.000) | -0.115378 | 0.016890 | 0.000004 | 0.001340 |
| 4 | stewart | center_frame_stewart | direct_unplanned | ok | arm2 | yes | (0.026, -0.018, 0.000) | -0.105917 | 0.016804 | 0.004420 | 0.000780 |
| 5 | frame | lower_right_frame | direct_unplanned | ok | arm2 | n/a | (0.026, -0.018, 0.000) | -0.009618 | 0.015843 | 0.000004 | 0.001789 |
| 6 | stewart | lower_right_frame_stewart | direct_unplanned | ok | arm2 | yes | (0.026, -0.018, 0.000) | -0.131605 | 0.017090 | 0.005610 | 0.001057 |

## Interpretation

- The mother frame is a single fixed `platform_frame` in the scene.
- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.
- Each child frame receives its own randomized pickup-center offset unless `--base` is used.
- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.
- Previous inserts remain visible at their installed pose while the next child frame is grasped.
- With `--include-stewart`, every frame insert is followed by a single-arm grasp of an existing Stewart strut and a placement on that frame's top hexagon center.
- `final alignment` is frame docking endpoint error for frame rows and top-center XY error for Stewart rows.
- Stewart geometry is unchanged. Transport uses a validated grasp point on an existing strut after finger closure; the temporary platform rigid body permits x/y/z/yaw and remains level.
