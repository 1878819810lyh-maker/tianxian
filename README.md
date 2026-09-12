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
│   ├── run_stewart_single_arm_demo.py      # Stewart 工位 + 单臂自动抓取新增入口
│   ├── train_ppo_residual_policy.py        # PPO residual policy 训练入口，保存最好策略和训练曲线
│   ├── grasp_rl_env.py                     # rollout-level MuJoCo 抓取环境封装
│   ├── evaluate_grasp_rl_env.py            # 多次抓取统计评估
│   ├── hex_frame_assembly_scene.xml        # 自动生成的 MuJoCo 场景文件
│   └── output/                             # 训练、报告、轨迹、视频等输出
├── backframe_full_project/                 # 原始背架/杆件模型和 STL 网格
├── stewart_unique_parts/                   # SolidWorks Stewart 原始零件/装配文件
├── Stewart_URDF/                           # 旧版 Stewart 固定 URDF/CAD 导出资源
├── Stewart_URDF_one_third/                 # 当前使用的三分之一尺寸 Stewart URDF/STL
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

## Stewart 平台文件说明

Stewart 资源包括：

- `stewart_unique_parts/*.SLDPRT`：SolidWorks 零件文件。
- `stewart_unique_parts/*.SLDASM`：SolidWorks 装配体文件；不能通过改后缀直接变成 URDF。
- `Stewart_URDF/`：保留的旧版固定 URDF 和 CAD 导出 STL。
- `Stewart_URDF_one_third/stewart_platform_fixed_one_third.urdf`：当前使用的固定整体 URDF，尺寸为原 CAD 的三分之一，底面原点保持 `Z=0`。
- `Stewart_URDF_one_third/meshes/stewart_platform.stl`：当前 URDF 引用的 SolidWorks 总装 STL。

新旧文件夹中的 STL 哈希相同，几何仍是约 `1.50 m x 1.50 m x 1.36 m`、`978840` 个三角面的原始 CAD 网格；one-third URDF 本身使用 `0.000333333...` mesh scale 和 `Z=-0.425 m` origin。当前 Demo 为匹配机械架中心区域，运行默认尺度进一步设为相对原始 CAD 的 `0.1`，运行外形约为 `0.150 m x 0.150 m x 0.136 m`。MuJoCo 默认使用按该运行尺度生成的低面数代理模型，标定码、原有支链抓取点和架顶放置高度也统一随 `--stewart-scale` 计算，没有另建中心杆或改变装配流程。

这次尺寸调整只作用于 Stewart：六边机械架仍使用 `FRAME_SCALE = 0.22`，双臂机器人仍使用 `ROBOT_SCALE = 0.96`，两者没有随 `--stewart-scale` 缩放。

现有六边体文件来自 `backframe_full_project/meshes/beijia_*`，工程语义上更适合作为“背架/支撑架模块”解释。Stewart 平台可以理解为背架与天线之间的姿态调整平台。当前新增功能包含两部分：多架子 demo 中可选执行“机械架 -> Stewart”交替组合装配，以及单独的 Stewart 平台本体单臂抓取 demo。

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

可选参数 `--include-stewart` 会把 Stewart 平台真正加入连续工序，而不只是显示背景模型。两种拓扑都会执行同一交替顺序：

```text
机械架 1 -> Stewart 1 -> 机械架 2 -> Stewart 2 -> 机械架 3 -> Stewart 3
```

每个平台的目标 `x/y` 直接取它前一个已装机械架的实际中心，目标高度取该机械架顶面高度，yaw 与该机械架一致。因此 `single_mother` 是三个“机械架 + 平台”组合单元装到同一母架的三个接口；`chain` 是机械架继续前后串接，每个已接机械架顶面再安装自己的平台。平台步骤强制使用 `single_auto`：固定相机和平台偏心 AprilTag 估计来料位姿，自动比较左/右臂的 IK 误差和 MuJoCo 几何净空，夹爪接近并闭合 Stewart 模型的一根预设近侧原有支链杆；只有原有杆件进入夹爪闭合区后才启用 MuJoCo 抓持约束。平台运输刚体保留 `x/y/z/yaw` 四个自由度，暂不模拟 Stewart 内部六自由度运动，并在架顶中心稳定后再张开夹爪、解除约束。这个抓取扩展只增加不可见的位姿参考 site 和碰撞属性，不向 Stewart 增加中心杆、夹持色带或其他可见结构。
三个 Stewart 在供料盘上使用统一的抓取 yaw，不再把最终安装的 `0/+60/-60 deg` 方向提前带到供料位；夹爪锁定原有支链后，平台才在搬运段平滑转到对应目标 yaw。如果未锁定，本体和手臂保持在抓取位重试，不会继续空跑搬运动画。Stewart 标定码与平台共用刚体父节点和显隐状态：平台尚未进入当前工序时标定码不会单独漂浮，进入工序后随平台一起运动。架顶承托碰撞面始终不可见，供料盘不再显示黄色顺序调试小球。两种拓扑都会把 Stewart 托盘整体布置到当前装配包络外；每个平台再根据目标接口方向，以原有支链真实抓取点为基准反算机械臂供料站位，避免机械臂从已装架子背后穿过。

夹爪在闭合过程中持续检查到原有支链的实际距离，进入 `0.035 m` 闭合区就建立真实 MuJoCo 约束，不再等到夹爪完全闭合后错过最佳接触时刻。平台在托盘抓取段和架顶放置段都启用刚性接触；最终下放段抑制自由平台残余速度，避免平台下冲后弹回造成视觉跳动和瞬时穿模。

`base` 和随机模式都适用于这六工步组合装配。加 `--base` 时，机械架和 Stewart 使用固定基准来料偏移；不加时，三个机械架分别独立采样 XYZ 来料偏移，三个 Stewart 分别独立采样 XY 来料偏移，并经过固定相机手眼估计、residual policy 和 PBVS 修正。Stewart 底面高度由固定供料托盘支撑面决定，不随机 Z，避免平台悬空或嵌入托盘。随机采样只影响供料抓取位姿，不改写装配几何关系：每个 Stewart 的目标始终由紧邻前一步机械架的最终位姿计算，`chain` 中后一个机械架也始终从前一个已装架子更新父级接口。可用 `--vision-seed <N>` 复现某次随机试验。

待装架子队列采用托盘式放料区：每个架子有独立槽位、挡边和顺序标记；当前被抓架子由可运动的 `carried_frame` 表示。动画里每一步都有四段：供料区抓取、悬吊平移、接口对准、插接释放。装配位统一用 SE(2) 位姿 `(x, y, yaw)` 表示：目标接口边、子架子插接边、可视化目标架、接口标记和 CSV 端点误差全部使用同一套正六边体几何公式。机器人本体的装配站位会沿接口外法线留出 stand-off，避免悬吊本体压到母架或子架中心。

机械架-only 模式仍保持原参数语义：默认按原来的直线平移，加 `--rrt-connect` 才启用 2D RRT-Connect，加 `--shortcut` 再做贪心平滑和随机两点直连。组合装配加 `--include-stewart` 后，为防止已装平台被后续工序穿过，安全规划会强制生效：悬吊基座按母架、已装机械架和当前拓扑构造 RRT 路径；跨工序回程使用覆盖展开手臂的加大安全包络；被夹持机械架还会单独规划中心轨迹，先绕到接口外侧预装点再受控对接。工序切换采用“保持当前构型垂直抬升 -> 高位连续收臂 -> 高位沿 RRT 路径平移 -> 供料点上方下降”，不会在原高度把伸展机械臂直接横扫过已装组件。

RRT 起点、终点或搜索失败时程序直接在终端报错，绝不会退回穿障直线。轨迹以 MuJoCo `mj_geomDistance` 做 mesh/primitive 几何距离审计，分别记录“整机对已装结构”“搬运工件对已装结构”“整机对当前被抓工件”三类最小间隙；抓取时只排除夹指与目标杆件的预期接触，腕部、其他连杆、相邻支链以及释放和下一工序转场仍全部检测。`--include-stewart` 或显式 `--rrt-connect` 模式下，非预期穿透超过 `1 mm` 时程序拒绝输出轨迹；机械架-only 默认 direct 为兼容旧演示只记录风险值，不启用硬门槛。这里仍不是完整的 12 关节联合 RRT-Connect：机械臂采用连续 IK、分阶段撤离/收拢和精确碰撞门控，悬吊基座与工件中心使用 RRT-Connect。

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

以上三条是机械架-only 的参数规则。命令加 `--include-stewart` 后，为保证六步组合装配安全，RRT-C、回程展开臂包络和工件中心避障会强制启用；`--shortcut` 仍决定是否额外做随机两点捷径优化。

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

上面 Base/Random、开环/闭环、direct/RRT-C/shortcut 的任意命令都可以追加 `--include-stewart`，变成对应的机械架/平台组合装配，不需要换脚本。例如随机来料、PPO、chain、RRT-C + shortcut：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --assembly-topology chain \
  --include-stewart \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --shortcut
```

viewer 只打开一次。不加 Stewart 时按 `upper_left_frame -> center_frame -> lower_right_frame` 连续播放；加 Stewart 时按 `upper_left_frame -> Stewart 1 -> center_frame -> Stewart 2 -> lower_right_frame -> Stewart 3` 连续播放。每一步都会先去供料位置抓取当前零件，再带着零件平移到装配位置；已经装好的机械架与平台会保留在各自最终位置。

机械架-only 默认总时长为 `36s`；组合装配默认总时长已从 `72s` 调整为 `90s`，六个工步约 15 秒/件，使接近、Stewart 抓取、高位搬运和最终闭环放置整体慢约 25%。组合装配不要把总时长压到 `12s` 以下：过短时 MuJoCo 抓持约束和撤离动作没有足够时间稳定，碰撞硬门槛会拒绝输出。仍可用 `--duration` 自定义总时长。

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

`multi_frame_summary.json` 里会记录完整交替 `steps`、`part_kind`、`assembly_topology`、`dock_parent_frame`、`dock_relation`、目标位姿、自动选臂结果、抓持约束结果、`robot_path_xy_m` 和 `path_planning`。`path_planning` 包含 `raw_waypoints / greedy_waypoints / shortcut_attempts / shortcuts_accepted / waypoints / path_length_m`。

`multi_frame_trajectory.csv` 里的 `transport_phase` 会标记 `pickup_at_supply / suspended_transfer / dock_at_interface / installed`，`robot_base_x_m/y_m` 会记录悬吊系统带动机械臂本体移动的轨迹。

`multi_frame_summary.json` 里的 `footprint_clearance` 会给出每对子架子的 `center_distance_m / signed_hex_gap_m / hex_clearance_ok`。这里按正六边形 footprint 做分离轴检查，不再使用矩形 AABB，因此正常贴边不会被误判成重叠。

`multi_frame_trajectory.csv` 的 `manipulator_static_frame_clearance_m` 是整机到当前可见装配体的精确距离，`payload_static_frame_clearance_m` 是搬运工件到当前装配体的精确距离，`manipulator_active_payload_clearance_m` 是双臂和悬吊本体到当前机械架/Stewart 的精确距离；对应最小值汇总到 `multi_frame_metrics.csv`。正值表示有间隙，零附近表示接触，负值表示穿透。程序允许 `1 mm` 数值容差；`--include-stewart` 或显式 `--rrt-connect` 模式超出后直接报错，不写出伪成功结果，机械架-only 默认 direct 仅保留风险记录。目标夹指与被抓杆件的接触按工序豁免，其余几何和释放后的状态不豁免。

判断是否对准主要看 `final_endpoint_mean_error_m`：机械架行表示两插接端点平均误差，Stewart 行表示平台中心与对应机械架顶面六边形中心的 XY 误差。平台是否真正完成抓持看 `grasp_constraint_succeeded`，闭合前几何验证看 `grasp_validation_error_m`，水平状态可在轨迹里看 `stewart_platform_tilt_deg`。Stewart 放置末段使用实际平台位姿误差闭环修正机械臂末端目标，并在中心位置保持后再释放；最终中心误差大于 `0.040 m` 时程序拒绝输出伪成功结果。`stewart_rod_tilt_deg` 仅作为旧 CSV 兼容别名保留，当前也写入平台整体倾角，不再表示新增杆件。`installed` 阶段夹爪已经释放，所以该阶段夹爪距离变大不代表装配失败。

## Stewart 工位与单臂抓取

Stewart 相关功能是新增可选项，不加参数时原来的单步、多架子 demo 行为不变。

单独查看“Stewart 平台本体 + 单臂自动抓取”：

```bash
python3 assembly_demo/run_stewart_single_arm_demo.py --base
```

独立 Stewart 演示默认时长已由 `14s` 调整为 `18s`，使单臂接近、夹紧已有斜撑杆、抬升、搬运和放置更容易观察；仍可通过 `--duration` 单独调整。

随机来料位置：

```bash
python3 assembly_demo/run_stewart_single_arm_demo.py
```

使用 PPO residual 策略：

```bash
python3 assembly_demo/run_stewart_single_arm_demo.py \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz
```

只生成轨迹、不弹 viewer：

```bash
python3 assembly_demo/run_stewart_single_arm_demo.py \
  --base \
  --no-viewer
```

录制 Stewart 单臂演示：

```bash
python3 assembly_demo/run_stewart_single_arm_demo.py \
  --base \
  --record-video \
  --no-viewer
```

执行“机械架 -> Stewart”交替连续装配：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --include-stewart
```

这条命令连续执行 6 个步骤，默认总时长为 90 秒；不加 `--include-stewart` 时仍是原来的 3 个机械架步骤，默认 36 秒。两个版本都保持一个 MuJoCo viewer/视频从开始播放到全部步骤结束，不会为每个零件重复退出。

接龙组合装配：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --assembly-topology chain \
  --include-stewart
```

随机来料组合装配，机械架与 Stewart 每一步都有独立随机偏移：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --include-stewart
```

带 Stewart 工位、PPO、RRT-C 和 shortcut 的连续汇报版本：

```bash
python3 assembly_demo/run_multi_frame_assembly_demo.py \
  --base \
  --include-stewart \
  --control-mode perception_rl \
  --policy-type ppo \
  --policy-path assembly_demo/output/policies/ppo_best_policy.npz \
  --shortcut
```

Stewart 单臂 demo 仍可独立运行；组合装配使用同一平台供料位重复供料。机械臂抓取代理模型原有的一根斜支链，不夹圆盘边缘，也不向平台增加中心杆、色带或夹持球。夹爪尚未到达原有支链时，平台不会提前跟随。

Stewart 默认使用低面数代理模型，因为当前 `Stewart_URDF_one_third/meshes/stewart_platform.stl` 仍是约 97.9 万三角面的完整 CAD STL，超过 MuJoCo 单个 STL mesh 的面数限制。因此 viewer 里的 Stewart 是按当前默认 `0.1` 运行尺度重建的约 `0.150 m x 0.150 m x 0.136 m` 仿真模型，不是高面数 STL 的直接渲染。`--stewart-use-cad-mesh` 仅为后续轻量网格接入保留，当前 STL 必须先减面并重新核对碰撞体。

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

`assembly_demo/output/` 下常见文件夹含义：

| 文件夹 | 来源脚本 | 作用 |
| --- | --- | --- |
| `comparison_report/` | `run_open_closed_comparison.py` | 单个背架抓取的开环/闭环对比报告、轨迹、指标图和视频 |
| `multi_frame_assembly/` | `run_multi_frame_assembly_demo.py` | 三机械架或“机械架/Stewart”六步连续装配的轨迹、指标、报告、视频 |
| `policies/` | `train_ppo_residual_policy.py` | PPO residual policy 训练结果、最好策略和训练曲线 |
| `stewart_single_arm/` | `run_stewart_single_arm_demo.py` | Stewart 平台本体单臂抓取、下放展示的轨迹和视频 |
| `antenna_sequence/` | 早期/扩展顺序装配实验 | 天线/顺序装配相关实验输出；不是当前主推荐入口 |
| `grasp_rl_eval/` | `evaluate_grasp_rl_env.py` | 多次抓取统计评估结果 |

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
4. Stewart 资源保留原始 SolidWorks 文件和固定版 URDF；MuJoCo 场景默认使用低面数 Stewart 代理工位，避免高面数 STL 影响实时仿真。
5. 闭环模式从标定码模拟视觉观测，加噪后用手眼矩阵反算待抓物体中心偏移。
6. `linear` 或 `ppo` residual policy 输出抓取目标 XYZ 修正量。
7. 接近目标时，腕部相机 PBVS 继续做近距离误差修正。
8. 每帧通过 IK 执行双臂或自动单臂抓取，并导出轨迹、误差、策略、可达性和视频。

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
