# Ordered Multi-Frame Assembly Report

## Setup

- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- random/base mode: `base`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260727_181129_base_multi_frame_seed159529359/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame step | IK status | selected arm | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) | video |
| ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| 1 | upper_left_frame | ok | arm2 | 0.016009 | 0.001587 | 0.000004 | 0.000682 | - |
| 2 | center_frame | ok | arm2 | 0.016857 | 0.002625 | 0.000004 | 0.000780 | - |
| 3 | lower_right_frame | ok | arm4 | 0.016079 | 0.002369 | 0.000004 | 0.001169 | - |
