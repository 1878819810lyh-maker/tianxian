# Hex Frame Robotic Grasping Demo

本项目是一个基于 MuJoCo 的多机械臂抓取/装配演示工程。当前版本在原始“固定位置开环抓杆件”的基础上，加入了固定相机、手眼标定矩阵、标定码位姿估计、residual RL 抓取修正、手腕相机 PBVS 视觉伺服，以及开环/闭环效果对比报告生成。

## 项目结构

```text
.
├── assembly_demo/
│   ├── hex_frame_assembly_demo.py          # 主仿真脚本：建场景、IK、开环/闭环控制、录制和导出
│   ├── run_open_closed_comparison.py       # 一键生成开环/闭环指标，并可选择弹窗或录制视频
│   ├── hex_frame_assembly_scene.xml        # 自动生成的 MuJoCo 场景文件
│   └── output/                             # 轨迹、报告、视频等导出结果
├── backframe_full_project/
│   ├── backframe_full_pose.xml             # 原始背架/杆件 MuJoCo 模型
│   ├── meshes/                             # STL 网格资源
│   └── README.txt
├── 改进说明.md                              # 算法改进说明与汇报口径
├── README.md                               # 本文件
└── .gitignore
```

## 依赖环境

推荐使用已有的 `mujoco` conda 环境运行：

```bash
conda activate mujoco
```

核心依赖：

- Python 3.10+
- `mujoco`
- `numpy`
- `opencv-python` 或 conda 中可用的 `cv2`，用于 MP4 写入
- `matplotlib`，用于生成指标图；没有时脚本会退化生成 SVG
- `ffprobe`，可选，用于校验 MP4 是否完整

项目还引用本机机械臂模型路径：

```text
/home/lyh/robot_fourarm/urdf/robot_fourarm_control_scene.xml
/home/lyh/robot_fourarm/meshes/
```

如果换机器运行，需要保证上述机械臂模型路径存在，或在 `assembly_demo/hex_frame_assembly_demo.py` 中修改 `ROBOT_XML`。

## 快速运行

检查场景和控制链路：

```bash
conda activate mujoco
python3 assembly_demo/hex_frame_assembly_demo.py --check --no-viewer
```

生成固定基准对比指标，并弹出 MuJoCo viewer 依次看开环和闭环抓取效果：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base
```

运行时会先弹出 `open_loop` 演示窗口；你关掉第一个窗口后，会自动弹出 `perception_rl` 闭环演示窗口。

输出位置：

```text
assembly_demo/output/comparison_report/runs/<run_id>/comparison_metrics.csv
assembly_demo/output/comparison_report/runs/<run_id>/comparison_metrics.png
assembly_demo/output/comparison_report/runs/<run_id>/comparison_report.md
assembly_demo/output/comparison_report/runs/<run_id>/run_config.json
assembly_demo/output/comparison_report/runs_index.csv
assembly_demo/output/comparison_report/latest/
```

每次运行都会生成独立的 `<run_id>` 文件夹，不会覆盖之前的结果。`latest/` 指向最近一次运行，`runs_index.csv` 会追加记录每次实验的偏移、seed 和核心指标。

如果需要同时录制开环/闭环 MP4，显式加 `--record-video`：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --record-video
```

录制视频输出：

```text
assembly_demo/output/comparison_report/runs/<run_id>/open_loop_demo.mp4
assembly_demo/output/comparison_report/runs/<run_id>/perception_rl_demo.mp4
```

随机待抓位置实验：

```bash
python3 assembly_demo/run_open_closed_comparison.py
```

随机模式随机的是待抓机器架整体中心位置 `x/y/z`，不是只随机抓取位姿；架子几何和姿态保持不变。默认随机范围为 `x/y = +/-0.08 m`、`z = +/-0.055 m`。随机模式同样会先跑开环指标、再跑闭环指标；如果不加 `--no-viewer`，viewer 会按顺序显示 IK 可达的模式。每次随机运行都会生成新的 run 文件夹。

如果随机位置太远导致闭环也抓不到，终端会打印：

```text
WARNING: 未进入机械臂工作空间，机械臂未到位
```

对应 run 的 `comparison_report.md` 会把 `perception_rl` 标记为“未进入机械臂工作空间，机械臂未到位”；`runs_index.csv` 中保存的状态码为 `out_of_workspace_arm_not_in_position`。

默认情况下，IK 不可达的模式不会弹出 viewer。如果你只是想看失败动画，可强制打开：

```bash
python3 assembly_demo/run_open_closed_comparison.py --show-unreachable-viewer
```

只生成轨迹、指标和图表，不弹出 viewer：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --no-viewer
```

使用固定相机或手腕相机视角打开 viewer：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --camera handeye_camera
python3 assembly_demo/run_open_closed_comparison.py --base --camera arm2_wrist_camera
```

只查看开环或只查看闭环效果：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --viewer-mode open_loop
python3 assembly_demo/run_open_closed_comparison.py --base --viewer-mode perception_rl
```

## 控制模式

主脚本支持两种控制模式：

```bash
python3 assembly_demo/hex_frame_assembly_demo.py --control-mode open_loop
python3 assembly_demo/hex_frame_assembly_demo.py --control-mode perception_rl
```

- `open_loop`：机械臂按名义固定抓取位置运动，不使用视觉估计；当待抓物体位置发生偏移时，会出现明显抓取对准误差。
- `perception_rl`：通过固定相机和手眼标定矩阵估计标定码位姿，再用 residual RL 修正抓取目标，接近杆件时用手腕相机 PBVS 做近距离视觉伺服修正。

## 闭环实现细节

当前闭环对应 `--control-mode perception_rl`，代码里的实际链路不是“端到端黑盒策略”，而是一个分成三段的可解释控制流程：固定相机粗定位、线性 residual RL 修正、手腕相机 PBVS 近距离收敛。核心入口在 `assembly_demo/hex_frame_assembly_demo.py` 的 `estimate_pickup_bias_from_fiducial()`、`LinearResidualPolicy`、`refine_bias_with_wrist_pbvs()`、`pbvs_blend()` 和 `run_demo()`。

### 1. 固定相机做粗定位

仿真里待抓件上放了一个固定偏移的标定码 `carried_frame_fiducial`。闭环开始时，脚本会先构造手眼标定矩阵 `world_T_handeye_camera`，再把真实待抓件中心偏移投影到相机坐标系中，加入毫米级观测噪声，最后通过手眼矩阵把噪声观测变回世界坐标系：

1. 根据真实待抓偏移生成标定码真实位姿。
2. 将标定码变换到相机坐标系。
3. 给相机观测叠加噪声，模拟视觉检测误差。
4. 用 `world_T_handeye_camera` 反投影到世界坐标系。
5. 再减去标定码到物体中心的固定偏置，得到待抓物体的估计位姿。

这一步输出的是一个视觉残差 `raw_xyz_error`，它就是后续 residual RL 的输入。

### 2. residual RL 做抓取修正

`LinearResidualPolicy` 是一个轻量的线性残差策略，不依赖训练框架。它学习的是一个三维线性映射 `a = W * observation`，其中：

- `observation` 是固定相机估计得到的 XYZ 残差。
- `action` 是对抓取目标施加的 XYZ 修正量。

训练方式也很直接：脚本用随机中心偏移生成合成样本，把“带噪观测”和“真实偏移”成对收集起来，然后用带 $10^{-4}$ 正则的最小二乘闭式解求出 gain 矩阵。也就是说，这个 RL 更像一个在线可解释的 residual policy，而不是深度网络策略。

训练完成后，脚本会把 `raw_xyz_error` 输入策略，得到 `rl_xyz_correction`，再把这个修正量作为抓取目标的第一阶段补偿。对应代码路径是：

- `estimate_pickup_bias_from_fiducial()` 里调用 `policy.train()` 和 `policy.act()`。
- 训练结果会记录到 `policy_gain` 和 `training_reward_mean`，用于导出和汇报。

### 3. 手腕相机 PBVS 做近距离微调

当机械臂接近杆件之后，闭环会切到手腕相机 PBVS。这里不是重新做一次全局定位，而是对 RL 给出的修正结果继续做局部收敛：

- `refine_bias_with_wrist_pbvs()` 以 RL 输出的偏移作为初值。
- 每一轮都用 `WRIST_PBVS_NOISE_STD` 生成一个带噪的腕部测量值。
- 通过 `estimate += 0.58 * (measurement - estimate)` 逐步逼近真实偏移。
- 默认迭代次数由 `--pbvs-steps` 控制，脚本默认是 5 次。

因此，PBVS 在这里的作用是把 RL 的“粗修正”进一步压到更稳定的局部误差范围内，重点解决接近抓取时的毫米级残差。

### 4. RL 与 PBVS 的时序融合

闭环不是一开始就把 PBVS 全量接管，而是按时间阶段做平滑融合：

- 早期主要使用固定相机 + RL 的修正结果。
- 在接近 `GRASP_TOUCH_END` 的阶段，`pbvs_blend()` 会把 RL 结果平滑过渡到 PBVS 结果。
- 后续抓取、插入阶段则主要使用 PBVS 修正后的偏移。

在每一帧里，脚本都会计算：

1. 当前阶段的有效偏移 `active_estimated_offset_xyz`。
2. 估计偏移和真实偏移之间的差 `perception_delta`。
3. 随阶段变化的衰减系数 `pickup_bias_scale(u)`。
4. 最终加到双臂 IK 目标上的 `perceived_target_shift`。

所以，闭环真正影响机械臂动作的是这条链路：

`固定相机估计 -> RL 修正 -> PBVS 收敛 -> 目标偏移注入到双臂 IK`

这也是 `perception_rl` 模式和 `open_loop` 模式最核心的区别：前者会随着视觉估计不断更新抓取目标，后者始终使用名义固定位姿。

## 开环与闭环实际对比

`run_open_closed_comparison.py` 每次实验都会用同一个待抓机器架中心偏移，分别跑一次 `open_loop` 和一次 `perception_rl`。因此两者对比的是同一个随机/基准场景，不是两次不同场景。

| 对比项           | open_loop                                | perception_rl                                                                     |
| ---------------- | ---------------------------------------- | --------------------------------------------------------------------------------- |
| 待抓机器架       | 同一个真实中心偏移 `x/y/z`               | 同一个真实中心偏移 `x/y/z`                                                        |
| 机械臂目标来源   | 名义固定抓取位姿，默认认为待抓件没有偏移 | 固定相机识别标定码，经手眼矩阵得到偏移估计，再由 RL + PBVS 修正                   |
| 是否使用相机     | 不使用                                   | 使用 `handeye_camera` 粗定位，`arm2_wrist_camera`/`arm4_wrist_camera` 近距离 PBVS |
| 是否修正抓取目标 | 不修正，`estimated offset = 0`           | 修正，`estimated offset ~= true offset`                                           |
| 主要现象         | 待抓件偏移后夹爪容易抓偏                 | 夹爪目标随视觉估计移动，接触阶段误差降低                                          |

代码层面的核心差异在 `assembly_demo/hex_frame_assembly_demo.py`：

- 开环：`estimated_pickup_offset_xyz = [0, 0, 0]`，机械臂仍朝名义位置抓；真实待抓架子由 `--part-offset-x/y/z` 移到新中心位置。
- 闭环：先通过标定码和 `world_T_handeye_camera` 估计待抓架中心偏移，再用 `LinearResidualPolicy` 和手腕相机 PBVS 得到 `estimated_pickup_offset_xyz`，IK 目标随这个估计偏移移动。

报告里主要看：

- `contact mean grip error (m)`：接触/闭合阶段双夹爪到真实杆件的平均距离。闭环应显著小于开环。
- `contact min grip error (m)`：最接近杆件时的误差。若仍然很大，说明机械臂未到位。
- `RL/PBVS residual (m)`：闭环估计的偏移和真实偏移之间的残差。
- `status`：如果显示“未进入机械臂工作空间，机械臂未到位”，说明该随机位置过远，当前机械臂/IK 没有成功到位。

## 核心实现

### 1. 场景自动生成

`hex_frame_assembly_demo.py` 会读取：

- `backframe_full_project/backframe_full_pose.xml`
- `/home/lyh/robot_fourarm/urdf/robot_fourarm_control_scene.xml`

然后生成 `assembly_demo/hex_frame_assembly_scene.xml`。生成场景包含：

- 平台背架和待抓背架
- 双主机械臂 `arm2`、`arm4`
- 固定 eye-to-hand 相机 `handeye_camera`
- 腕部 eye-in-hand 相机 `arm2_wrist_camera`、`arm4_wrist_camera`
- 待抓物体上的标定码 `carried_frame_fiducial`
- 手眼标定矩阵 `world_T_handeye_camera`

### 2. 视觉定位与手眼标定

仿真中用标定码模拟 AprilTag/ArUco 类视觉定位流程：

1. 根据真实待抓物偏移生成标定码位姿。
2. 在相机坐标系加入毫米级观测噪声。
3. 通过 `world_T_handeye_camera` 转换到机器人工作坐标系。
4. 根据标定码到待抓物体的固定偏移估计待抓物体位姿。

### 3. residual RL 抓取修正

`LinearResidualPolicy` 用随机中心位置偏移 episode 训练一个轻量 residual policy：

- 输入：视觉估计得到的 XYZ 残差。
- 输出：抓取目标的 XYZ 修正量。
- 作用：把开环名义抓取位姿修正到估计的真实待抓位置附近。

### 4. 手腕相机 PBVS

闭环模式在接近杆件时会启用手腕相机 PBVS 修正：

- 固定相机提供粗定位。
- residual RL 输出初始修正。
- 手腕相机提供近距离误差反馈。
- PBVS 迭代减小夹爪到杆件的视觉残差。

当前 PBVS 是仿真管线，重点展示数据流和控制接口；后续可替换为真实图像检测和真实视觉伺服控制律。

### 5. 双臂 IK 与数据导出

脚本每帧根据抓取目标求解双臂 IK，并导出：

- 物体轨迹
- 双夹爪位置
- 夹爪到杆件误差
- 插入终点误差
- 视觉估计误差
- RL/PBVS 修正量

这些数据用于生成 `comparison_metrics.csv`、`comparison_metrics.png` 和 `comparison_report.md`。

## 汇报建议

汇报时建议展示：

1. MuJoCo viewer 或 `open_loop_demo.mp4`：说明固定位置开环抓取在待抓件偏移时容易抓偏。
2. MuJoCo viewer 或 `perception_rl_demo.mp4`：说明视觉定位 + RL + PBVS 能修正抓取目标。
3. `comparison_metrics.png`：展示接触/闭合阶段夹爪到杆件误差下降。
4. `comparison_report.md`：复制其中的指标表格到汇报文档。

常用指标：

- `contact mean grip error`：接触/闭合阶段双夹爪到真实杆件的平均距离，越小越好。
- `final endpoint mean error`：最终插入孔位对齐误差。
- `RL/PBVS residual`：算法估计偏移与真实偏移之间的残差。

## 常见问题

### 视频打不开

如果录制过程中被中断，MP4 可能没有写入完整的 `moov atom`。重新运行：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --record-video
```

脚本会用 `ffprobe` 校验生成的视频完整性。

### 无显示环境录制失败

脚本默认设置 `MUJOCO_GL=egl` 做离屏渲染。如果机器不支持 EGL，可尝试：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --record-video --mujoco-gl osmesa
```

### Viewer 出现 GLXBadWindow 或 SIGSEGV

这类错误通常来自 MuJoCo/GLFW/OpenGL 窗口销毁或显示环境，不代表指标计算失败。脚本会先写完 CSV、JSON、Markdown 和图表，再打开 viewer；如果 viewer 崩溃，报告仍然保留。

稳定批处理建议用：

```bash
python3 assembly_demo/run_open_closed_comparison.py --no-viewer
```

如果需要可视化但 viewer 不稳定，用离屏录制替代：

```bash
python3 assembly_demo/run_open_closed_comparison.py --record-video --no-viewer
```

### 录制太慢

默认使用 854x480。可进一步降低分辨率：

```bash
python3 assembly_demo/run_open_closed_comparison.py --base --record-video --width 640 --height 360
```

## 说明

当前工程是算法演示骨架，不是完整真实机器人部署系统。真实部署时需要替换为真实相机图像检测、真实手眼标定结果、真实机器人控制接口和接触/力控闭环。
