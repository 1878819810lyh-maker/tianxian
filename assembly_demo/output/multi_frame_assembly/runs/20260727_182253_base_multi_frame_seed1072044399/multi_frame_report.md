# Ordered Multi-Frame Assembly Report

## Setup

- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `frame_sequence_view`
- random/base mode: `base`
- chart: `assembly_demo/output/multi_frame_assembly/runs/20260727_182253_base_multi_frame_seed1072044399/multi_frame_metrics.png`

## Ordered Frame Inserts

| order | frame step | IK status | selected arm | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) | video |
| ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| 1 | upper_left_frame | ok | arm2 | 0.015800 | 0.001417 | 0.000004 | 0.001274 | - |
| 2 | center_frame | ok | arm4 | 0.017364 | 0.002848 | 0.000004 | 0.000907 | - |
| 3 | lower_right_frame | ok | arm4 | 0.017371 | 0.003213 | 0.000004 | 0.001994 | - |
