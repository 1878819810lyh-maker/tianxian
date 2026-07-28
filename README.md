# Hex Frame Robotic Grasping Demo

本项目是一个基于 MuJoCo 的多机械臂抓取/装配演示工程。当前版本把流程分成三件事：

- **训练**：单独训练 PPO residual policy，保存最好一轮策略、训练指标 CSV 和指标图。
- **推理/演示**：开环或闭环执行单步抓取，也可以按顺序执行多六边形机械架子拼接；可选固定基准位置或随机来料位置，可选 viewer 和 MP4 录制。
- **统计评估**：抓多次并输出平均指标、每次轨迹和汇报表格。

机械臂、架子、杆件网格模型保持不变；算法侧加入了固定相机、手眼标定矩阵、标定码位姿估计、轻量 residual policy、PPO residual policy、手腕相机 PBVS、单臂自动选择、多次统计评估和多六边形架子顺序拼接。

## 项目结构

```text
.
├── assembly_demo/
│   ├── hex_frame_assembly_demo.py          # 主仿真脚本：场景、IK、开环/闭环、录制、轨迹导出
│   ├── run_open_closed_comparison.py       # 推理/演示入口：同一场景下跑 open_loop 与 perception_rl
│   ├── run_multi_frame_assembly_demo.py    # 多六边形机械架子顺序拼接入口
│   ├── train_ppo_residual_policy.py        # PPO residual policy 训练入口，保存最好策略和训练曲线
│   ├── grasp_rl_env.py                     # rollout-level MuJoCo 抓取环境封装
│   ├── evaluate_grasp_rl_env.py            # 多次抓取统计评估
│   ├── hex_frame_assembly_scene.xml        # 自动生成的 MuJoCo 场景文件
│   └── output/                             # 训练、报告、轨迹、视频等输出
├── backframe_full_project/                 # 原始背架/杆件模型和 STL 网格
├── 改进说明.md                              # 面向汇报的算法说明
├── README.md
└── .gitignore
```

## 依赖环境

推荐使用已有的 `mujoco` conda 环境：

```bash
conda activate mujoco
```

核心依赖：

- Python 3.10+
- `mujoco`
- `numpy`
- `opencv-python` 或 conda 中可用的 `cv2`，用于 MP4 写入
- `matplotlib`，用于生成训练/对比图；没有时脚本会退化生成 SVG
- `ffprobe`，可选，用于校验 MP4 是否完整

项目还引用本机机械臂模型路径：

```text
/home/lyh/robot_fourarm/urdf/robot_fourarm_control_scene.xml
/home/lyh/robot_fourarm/meshes/
```

如果换机器运行，需要保证上述路径存在，或在 `assembly_demo/hex_frame_assembly_demo.py` 中修改 `ROBOT_XML`。

## 先检查场景

```bash
conda activate mujoco
python3 assembly_demo/hex_frame_assembly_demo.py --check --no-viewer
```

## PPO 训练

训练只用这个入口，不再用 demo 对比脚本“顺便训练”：

```bash
python3 assembly_demo/train_ppo_residual_policy.py \
  --epochs 40 \
  --episodes 512 \
  --validation-episodes 2048
```

训练逻辑是“视觉 XYZ 残差 -> 抓取 XYZ 修正量”的 PPO residual policy。每个 epoch 后会在验证集上计算指标，按 `validation_rmse_m` 自动选择最好一轮。

训练输出：

```text
assembly_demo/output/policies/ppo_training/<timestamp>/training_report.md
assembly_demo/output/policies/ppo_training/<timestamp>/training_metrics.csv
assembly_demo/output/policies/ppo_training/<timestamp>/training_metrics.png
assembly_demo/output/policies/ppo_training/<timestamp>/best_policy_summary.json
assembly_demo/output/policies/ppo_training/<timestamp>/epoch_policies/epoch_XXX.npz
assembly_demo/output/policies/ppo_best_policy.npz
assembly_demo/output/policies/ppo_residual_policy.npz
```

其中 `ppo_best_policy.npz` 是最好一轮策略；`ppo_residual_policy.npz` 是默认推理路径的拷贝。后续推理如果显式指定最好策略，使用：

```bash
--policy-path assembly_demo/output/policies/ppo_best_policy.npz
```

继续从已有策略训练：

```bash
python3 assembly_demo/train_ppo_residual_policy.py \
  --continue-policy \
  --epochs 20 \
  --episodes 512 \
  --validation-episodes 2048
```

## 四类推理 Demo

推理/demo 本质上就是执行抓取，不训练策略。`run_open_closed_comparison.py` 每次会用同一个待抓机器架位置，先生成 `open_loop` 指标，再生成 `perception_rl` 指标；viewer 显示哪个模式由 `--viewer-mode` 控制。

### 1. 开环对 base 推理

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --base \
  --viewer-mode open_loop
```

### 2. 开环对随机位置推理

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --viewer-mode open_loop
```

### 3. 闭环 RL 对 base 推理

轻量 residual policy：

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --base \
  --policy-type linear \
  --viewer-mode perception_rl
```

PPO residual policy：

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --base \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --viewer-mode perception_rl
```

### 4. 闭环 RL 对随机位置推理

轻量 residual policy：

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --policy-type linear \
  --viewer-mode perception_rl
```

PPO residual policy：

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --viewer-mode perception_rl
```

随机模式随机的是待抓机器架整体中心位置 `x/y/z`，不是只随机抓取位姿；架子几何和姿态保持不变。默认随机范围为 `x/y = +/-0.28 m`、`z = +/-0.155 m`。

如果随机位置太远，终端会打印：

```text
WARNING: 未进入机械臂工作空间，机械臂未到位
```

报告中的状态会写成“未进入机械臂工作空间，机械臂未到位”，索引状态码为 `out_of_workspace_arm_not_in_position`。默认情况下，IK 不可达的模式不会弹出 viewer；只想看失败动画时可加：

```bash
--show-unreachable-viewer
```

## 多架子顺序拼接 Demo

老师汇报建议优先展示这个入口。它不是只抓一个机械架子，而是把多个完整六边形机械架子像拼图一样连续装配；每个接口仍沿用原来“两端插针对两端插座”的相对关系。

1. `upper_left_frame`：上左侧六边形架子接口。
2. `center_frame`：中心六边形架子接口。
3. `lower_right_frame`：下右侧六边形架子接口。

默认每一步走闭环推理：悬吊/牵引系统先把机器人本体带到当前待抓子架子的供料位置附近，固定相机 + 手眼标定估计标定码位姿，使用 `linear` 或 `ppo` residual policy 修正抓取目标；夹住以后，悬吊/牵引系统带着机械臂和子架子一起平移回母架子或上一架子的对接口附近，接近时再用手腕相机 PBVS 精修正，最后由 IK 执行双臂或自动单臂插接。需要开环基线时，把控制模式切成 `--control-mode open_loop`。

支持两种连续装配拓扑：

- `single_mother`：默认模式。三个子架子都装到唯一母架子 `platform_frame` 的不同正六边体接口；接口 yaw 分别按 `0 deg / +60 deg / -60 deg` 旋转后反求子架子的中心位姿，不再是简单 XY 平移。
- `chain`：接龙模式。第 1 个子架子接母架子的原始接口，第 2 个子架子接第 1 个子架子，第 3 个子架子接第 2 个子架子；后续每一步都使用上一架子的实际中心和 yaw 来计算目标接口。

待装架子队列采用托盘式放料区：每个架子有独立槽位、挡边和顺序标记；当前被抓架子由可运动的 `carried_frame` 表示。动画里每一步都有四段：供料区抓取、悬吊平移、接口对准、插接释放。装配位统一用 SE(2) 位姿 `(x, y, yaw)` 表示：目标接口边、子架子插接边、可视化目标架、接口标记和 CSV 端点误差全部使用同一套正六边体几何公式。机器人本体的装配站位会沿接口外法线留出 stand-off，避免悬吊本体压到母架或子架中心。

默认悬吊系统按原来的直线平移，路径状态记录为 `direct_unplanned`。如果命令加 `--rrt-connect`，会启用 2D RRT-Connect：障碍物为母架和已经装好的子架子的正六边体 footprint，并带安全距离采样；直线段安全记录为 `straight`，需要绕行记录为 `rrt_connect`。如果命令加 `--shortcut`，会自动启用 RRT-Connect，并在 RRT 后做两层路径后处理：先做贪心直连平滑，再在路径弧长上随机抽两点做 shortcut；如果两点之间的直线无碰撞且路径更短，就用这条直线替换中间折线。每帧还会导出机械臂 link 到可见静态架子的近似包围球 clearance，用来发现“看起来可能穿模”的构型风险。

### 指令速查

以下命令默认使用 `single_mother` 拓扑，也就是三个子架子装到唯一母架子的不同接口。要切到接龙拓扑，在任意命令后追加：

```bash
--assembly-topology chain
```

场景位置规则：

- `base`：加 `--base`，使用固定基准来料位置。
- `random`：不加 `--base`，每次运行随机待抓子架子中心位置。

控制算法规则：

- 开环算法：`--control-mode open_loop`
- 闭环轻量 residual：`--control-mode perception_rl --policy-type linear`
- 闭环 PPO residual：`--control-mode perception_rl --policy-type ppo --policy-path assembly_demo/output/policies/ppo_best_policy.npz`

悬吊路径规则：

- 默认 direct：不加路径参数，状态记录为 `direct_unplanned`。
- RRT-C：加 `--rrt-connect`。
- RRT-C + shortcut：加 `--shortcut`，会自动启用 RRT-C。

#### Base 场景

开环 + direct：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode open_loop
```

开环 + RRT-C：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode open_loop \
  --rrt-connect
```

开环 + RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode open_loop \
  --shortcut
```

闭环轻量 residual + direct：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode perception_rl \
  --policy-type linear
```

闭环轻量 residual + RRT-C：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode perception_rl \
  --policy-type linear \
  --rrt-connect
```

闭环轻量 residual + RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode perception_rl \
  --policy-type linear \
  --shortcut
```

闭环 PPO residual + direct：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz
  --assembly-topology chain
```

闭环 PPO residual + RRT-C：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --rrt-connect
```

闭环 PPO residual + RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --shortcut
```

#### Random 场景

开环 + direct：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode open_loop
```

开环 + RRT-C：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode open_loop \
  --rrt-connect
```

开环 + RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode open_loop \
  --shortcut
```

闭环轻量 residual + direct：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode perception_rl \
  --policy-type linear
```

闭环轻量 residual + RRT-C：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode perception_rl \
  --policy-type linear \
  --rrt-connect
```

闭环轻量 residual + RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode perception_rl \
  --policy-type linear \
  --shortcut
```

闭环 PPO residual + direct：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz
```

闭环 PPO residual + RRT-C：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --rrt-connect
```

闭环 PPO residual + RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --shortcut
```

#### 常用附加参数

viewer 现在只打开一次，动画按 `upper_left_frame -> center_frame -> lower_right_frame` 连续播放。每一段都会先去供料位置抓取当前子架子，再夹着子架子平移到装配接口附近；上一件已经装好的子架子会留在场景中的真实装配位置。

默认连续动画总时长为 `36s`，相比之前 `18s` 把悬吊平移速度降到一半。需要继续变慢可以加大 `--duration`，例如：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --duration 48
```

只生成报告、不弹 viewer：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --no-viewer
```

稳定汇报建议录制一个完整连续 MP4：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --record-video \
  --no-viewer
```

如果想确认一定跑完整流程，优先看终端最后的 `Wrote continuous multi-frame assembly run`，以及输出目录里的 `multi_frame_trajectory.csv` 和 `multi_frame_metrics.csv`。

输出位置：

```text
assembly_demo/output/multi_frame_assembly/runs/<run_id>/multi_frame_metrics.csv
assembly_demo/output/multi_frame_assembly/runs/<run_id>/multi_frame_metrics.png
assembly_demo/output/multi_frame_assembly/runs/<run_id>/multi_frame_report.md
assembly_demo/output/multi_frame_assembly/runs/<run_id>/run_config.json
assembly_demo/output/multi_frame_assembly/runs/<run_id>/multi_frame_trajectory.csv
assembly_demo/output/multi_frame_assembly/runs/<run_id>/multi_frame_summary.json
assembly_demo/output/multi_frame_assembly/runs/<run_id>/multi_frame_continuous_demo.mp4
assembly_demo/output/multi_frame_assembly/latest/
```

`multi_frame_summary.json` 里会记录 `assembly_topology`、每个子架子的 `dock_parent_frame`、`dock_relation`、`target_port_yaw_deg`、`child_yaw_deg`、`rotated_plug_edge_xy_m`、`robot_path_xy_m` 和 `path_planning`，用于区分“同一母架多接口”和“接龙”，也能确认接口姿态与悬吊路径是否真的按规划执行。`path_planning` 里包含 `raw_waypoints / greedy_waypoints / shortcut_attempts / shortcuts_accepted / waypoints / path_length_m`。

`multi_frame_trajectory.csv` 里的 `transport_phase` 会标记 `pickup_at_supply / suspended_transfer / dock_at_interface / installed`，`robot_base_x_m/y_m` 会记录悬吊系统带动机械臂本体移动的轨迹。

`multi_frame_summary.json` 里的 `footprint_clearance` 会给出每对子架子的 `center_distance_m / signed_hex_gap_m / hex_clearance_ok`。这里按正六边形 footprint 做分离轴检查，不再使用矩形 AABB，因此正常贴边不会被误判成重叠。

`multi_frame_trajectory.csv` 里的 `manipulator_static_frame_clearance_m` 是机械臂 link 到可见静态架子的近似包围球 clearance；`multi_frame_metrics.csv` 里汇总为 `min_manipulator_static_frame_clearance_m`。它是风险指标，不是严格 mesh 级连续碰撞证明；如果这个值明显为负，说明对应阶段需要进一步做关节空间避障或重选站位/手臂。

判断是否对准主要看 `final_endpoint_mean_error_m`；判断抓取是否贴住杆件主要看 `contact_mean_grip_error_m`。`installed` 阶段夹爪已经释放/撤离，所以该阶段的夹爪距离变大不代表插接失败。

如果只想单独对某一个机械架子接口做开环/闭环对比，用原来的对比脚本加 `--assembly-step`：

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --base \
  --assembly-step upper_left_frame \
  --camera frame_sequence_view
```

## Viewer 与录制

默认会弹出 MuJoCo viewer。只生成数据不弹窗：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --no-viewer
```

录制 MP4 需要显式加 `--record-video`：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --record-video
```

录制输出：

```text
assembly_demo/output/comparison_report/runs/<run_id>/open_loop_demo.mp4
assembly_demo/output/comparison_report/runs/<run_id>/perception_rl_demo.mp4
```

录制分辨率可调，默认较稳的是 854x480；如果机器显卡/离屏渲染没问题，可以改 720p：

```bash
python3 assembly_demo/run_open_closed_comparison.py \
  --base \
  --record-video \
  --width 1280 \
  --height 720
```

切换相机视角：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --camera handeye_camera
python3 assembly_demo/run_open_closed_comparison.py --base --camera arm2_wrist_camera
python3 assembly_demo/run_open_closed_comparison.py --base --camera frame_sequence_view
```

单臂自动选择：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --grasp-mode single_auto
```

## 输出位置

每次推理/对比都会生成独立 run 目录，不覆盖旧结果：

```text
assembly_demo/output/comparison_report/runs/<run_id>/comparison_metrics.csv
assembly_demo/output/comparison_report/runs/<run_id>/comparison_metrics.png
assembly_demo/output/comparison_report/runs/<run_id>/comparison_report.md
assembly_demo/output/comparison_report/runs/<run_id>/run_config.json
assembly_demo/output/comparison_report/runs/<run_id>/open_loop_trajectory.csv
assembly_demo/output/comparison_report/runs/<run_id>/perception_rl_trajectory.csv
assembly_demo/output/comparison_report/runs_index.csv
assembly_demo/output/comparison_report/latest/
```

`latest/` 指向最近一次运行；`runs_index.csv` 会追加记录每次实验的偏移、seed、策略类型和核心指标。

## 模式和术语

| 名称 | 所属层级 | 含义 | 汇报用途 |
| --- | --- | --- | --- |
| `open_loop` | 完整 demo 控制模式 | 不用相机、不修正偏移，按名义固定抓取位姿执行 | 开环基线视频和指标 |
| `perception_rl` | 完整 demo 控制模式 | 固定相机手眼估计 + residual policy + 手腕 PBVS + IK 执行 | 算法闭环视频和指标 |
| `linear` | 闭环 residual policy | 轻量线性残差策略，默认可用，运行快 | 稳定演示用闭环策略 |
| `ppo` | 闭环 residual policy | 加载训练好的 PPO residual policy 做推理 | 展示训练得到的策略 |
| `upper_left_frame/center_frame/lower_right_frame` | 多架子装配步骤 | 多个完整六边形架子依次插到目标基架不同接口 | 体现拼图式装配顺序，不只是抓一个零件 |
| `zero` | rollout-level 动作策略 | `action=[0,0,0]` | 环境评估里的不修正基线 |
| `vision` | rollout-level 动作策略 | 直接用带噪相机观测偏移作为 action | 视觉直接修正基线 |
| `oracle` | rollout-level 动作策略 | 用真实偏移作为 action | 仿真上限参考，不能当真实系统方法 |

注意：`perception_rl` 里的 `rl` 是历史命名，它不等于一定使用 PPO。实际闭环策略由 `--policy-type linear/ppo` 决定。

## 多次抓取统计

rollout-level 环境把一次完整 MuJoCo 抓取封装成一个 `step(action)`，适合做 10 次统计：

```bash
python3 assembly_demo/evaluate_grasp_rl_env.py \
  --trials 10 \
  --policies zero vision ppo oracle \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --grasp-mode single_auto
```

默认是随机待抓位置；固定基准位置加 `--base`：

```bash
python3 assembly_demo/evaluate_grasp_rl_env.py \
  --base \
  --trials 10 \
  --policies zero vision ppo oracle \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --grasp-mode single_auto
```

统计输出：

```text
assembly_demo/output/grasp_rl_eval/<timestamp>/evaluation_report.md
assembly_demo/output/grasp_rl_eval/<timestamp>/summary_metrics.csv
assembly_demo/output/grasp_rl_eval/<timestamp>/per_trial_metrics.csv
```

奖励函数：

```text
reward = success_bonus
         - 20.0 * contact_mean_grip_error_m
         - 5.0  * endpoint_mean_error_m
         - 2.0  * ik_fail
         - 0.02 * ||action||^2
```

这个环境是 rollout-level，不是每个仿真步输出关节动作的低层 Gym 环境。

## 开环与闭环实际对比

`run_open_closed_comparison.py` 每次实验用同一个真实待抓机器架中心偏移，分别跑 `open_loop` 和 `perception_rl`。因此两者对比的是同一个 base/random 场景。

| 对比项 | open_loop | perception_rl |
| --- | --- | --- |
| 待抓机器架 | 同一个真实中心偏移 `x/y/z` | 同一个真实中心偏移 `x/y/z` |
| 目标来源 | 名义固定抓取位姿 | 固定相机识别标定码，经手眼矩阵得到偏移估计，再由 residual policy + PBVS 修正 |
| 是否使用相机 | 不使用 | 使用 `handeye_camera` 粗定位，使用腕部相机做 PBVS |
| 是否修正抓取目标 | 不修正，`estimated offset = 0` | 修正，`estimated offset ~= true offset` |
| 主要现象 | 待抓件偏移后夹爪容易抓偏 | 夹爪目标随视觉估计移动，接触阶段误差降低 |

主要看这些指标：

- `contact mean grip error (m)`：接触/闭合阶段 active gripper 到真实杆件的平均距离，越小越好。
- `contact min grip error (m)`：最接近杆件时的误差。
- `RL/PBVS residual (m)`：闭环估计的偏移和真实偏移之间的残差。
- `IK status`：是否进入机械臂工作空间、机械臂是否到位。

## 核心实现

1. `hex_frame_assembly_demo.py` 读取背架和四臂机器人模型，自动生成 MuJoCo 场景。
2. 场景内包含固定 eye-to-hand 相机 `handeye_camera`、腕部相机、标定码 `carried_frame_fiducial` 和 `world_T_handeye_camera`。
3. 多架子装配场景额外加入三组目标接口、后续待装六边形架子、半透明目标位姿和 `frame_sequence_view` 相机。
4. 闭环模式从标定码模拟视觉观测，加噪后用手眼矩阵反算待抓物体中心偏移。
5. `linear` 或 `ppo` residual policy 输出抓取目标 XYZ 修正量。
6. 接近目标时，腕部相机 PBVS 继续做近距离误差修正。
7. 每帧通过 IK 执行双臂或自动单臂抓取，并导出轨迹、误差、策略、可达性和视频。

## 常见问题

### 视频打不开

如果录制过程中被中断，MP4 可能没有写入完整的 `moov atom`。重新运行带 `--record-video` 的命令即可，脚本会用 `ffprobe` 校验生成的视频完整性。

### Viewer 出现 GLXBadWindow 或 SIGSEGV

这类错误通常来自 MuJoCo/GLFW/OpenGL 显示环境，不代表指标计算失败。稳定批处理建议用：

```bash
python3 assembly_demo/run_open_closed_comparison.py --no-viewer
```

需要可视化但 viewer 不稳定时，用离屏录制替代：

```bash
python3 assembly_demo/run_open_closed_comparison.py --record-video --no-viewer
```

如果默认 EGL 不可用，可尝试：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --record-video --mujoco-gl osmesa
```

## 说明

当前工程是算法演示骨架，不是完整真实机器人部署系统。真实部署时需要把合成标定码观测替换为真实 AprilTag/ArUco 检测，把仿真手眼矩阵替换为实测标定结果，并接入真实机器人控制接口和接触/力控闭环。
