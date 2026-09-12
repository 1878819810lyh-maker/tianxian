# Ordered Antenna Assembly Report

## Setup

- control mode: `perception_rl`
- policy type: `linear`
- policy path: `/home/lyh/my_project/my_project/assembly_demo/output/policies/ppo_best_policy.npz`
- grasp mode: `single_auto`
- camera: `antenna_sequence_view`
- random/base mode: `base`
- chart: `assembly_demo/output/antenna_sequence/runs/20260727_175442_base_antenna_sequence_seed2117687185/sequence_metrics.png`

## Ordered Steps

| order | step | IK status | selected arm | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) | video |
| ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| 1 | left_reflector | ok | arm2 | 0.016812 | 0.003107 | 0.000004 | 0.001388 | - |
| 2 | feed_boom | ok | arm2 | 0.015937 | 0.001262 | 0.000004 | 0.001866 | - |
| 3 | right_reflector | ok | arm2 | 0.017466 | 0.002958 | 0.000004 | 0.001183 | - |
