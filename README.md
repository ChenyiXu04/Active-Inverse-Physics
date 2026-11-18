# Physics · Astribot 主动交互数字孪生

这里保存 **2026-11-18 Meta-World drawer-open 抽屉实验**的必要模型、机械臂资源、重建方法与验证数据。克隆仓库后，环境加载不再依赖原电脑的 Downloads 或 Codex 项目路径。

## 仓库内容

| 路径 | 内容 |
|---|---|
| [`assets/astribot/`](assets/astribot/) | 实验使用的 Astribot MuJoCo 模型、18 个 STL 网格、控制接口、头部相机接口、夹爪触觉和工具接触力接口 |
| [`assets/metaworld/`](assets/metaworld/) | Meta-World 3.1.1 原抽屉组件及完整加载依赖：2 个 XML、3 个 STL，保留上游许可证 |
| [`experiments/drawer_open/`](experiments/drawer_open/) | 图像处理、主动操作、动力辨识、孪生生成和冻结后验证代码 |
| [`reference_run/`](experiments/drawer_open/reference_run/) | 本次记录的训练/验证数据、必要的高清观测、冻结模型、指标、图表和视频 |
| [`ASSET_MANIFEST.json`](ASSET_MANIFEST.json) | 资产来源说明、文件尺寸与 SHA-256；原物体和机器人资源按字节保留 |

本仓库只收录这次抽屉实验需要的资产，不包含整个 Meta-World 安装、Python 虚拟环境、缓存、完整重复视频帧或私有编译场景。参考数据保留 4 组用于几何重建/报告的 RGB-D；174 组完整观测和连续原始帧可以重新运行生成。训练和验证所用的视觉位移序列与完整 100 Hz 机器人记录均已保留。

## 安装

需要 Python 3.12 或以上；本次实际复验使用 Python 3.14.3、MuJoCo 3.16.0。依赖文件固定为本次验证的实际版本。

```sh
git clone https://github.com/ChenyiXu04/physics.git
cd physics
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

`--media` 导出视频时还需要系统中有 `ffmpeg`。无显示器 Linux 环境通常可先设置 `MUJOCO_GL=egl`，并提供可用的 EGL/OpenGL 驱动。模型计算复验不需要图形显示。

## 最快复验：独立抽屉 B

```sh
python experiments/drawer_open/reference_run/twin/demo.py --verify
```

仅使用独立 B 和已记录的接触力输入，不读取原 Meta-World 物体或 Astribot 资源。预期 RMSE 约 **2.50 mm**，最大误差约 **3.82 mm**。程序同时校验模型冻结哈希。

查看独立模型：

```sh
python experiments/drawer_open/reference_run/twin/demo.py --view
```

macOS 图形查看器可用 `mjpython` 代替 `python`。

## 从零重新执行整个实验

```sh
python experiments/drawer_open/run_experiment.py --output runs/drawer_001 --media
```

每次指定新的空目录；输出不覆盖参考数据。若 8769 端口已占用，可增加 `--port 8771`。不需要视频时省略 `--media`，相机采集和验证仍执行。

运行顺序：

1. 在独立服务中加载原抽屉与 Astribot，配置物理头部相机和机器人传感器。
2. 复现图像定位后选定的接近/抓取动作，执行小幅拉动、侧向试探和开端探测。
3. 采集 100 个短推拉片段及高清相机观测，拟合自由运动的有效质量与阻尼；通过反向推回观察闭端。
4. 根据可见点云建立新的几何模型，写入冻结哈希和验证判据。
5. 执行冻结后新的 60 个控制片段；分别验证相同实际接触力和相同 Astribot 控制指令下的独立 B。
6. 可选生成数值图表、完整头部视频与 A/B 视频。

这是一键**复现已经完成的探索流程**：抓取位置、观察区域及动作方案来自原实验的视觉分析，不是声称每次运行都重新自主发现物体的新盲测策略。原实验中的人工/交互式决策已固化为可复现步骤。

## 使用保存的数据重新计算

```sh
# 使用相机位移与实际工具接触力重新拟合（写入 reference_run/analysis）
python experiments/drawer_open/fit_dynamics.py

# 校验冻结模型，重放保存的新动作实际接触力
python experiments/drawer_open/validate_force.py

# 独立 B 中执行相同的 Astribot 控制指令；需要图形渲染环境
python experiments/drawer_open/validate_robot.py
```

脚本默认读取 `reference_run`。分析其他运行时，先设置 `DRAWER_RUN_DIR` 为该次输出目录。原始 A 资源仅由 `service/loader.py` 供环境加载；不要将它们用于辨识。`build_twin.py` 会重新生成模型和冻结文件，**不要将重新拟合后的模型当成原冻结模型**；保留原参考结果时应在单独输出副本上操作。

## 记录的结果

| 项目 | 结果 |
|---|---:|
| 观察到的开合行程 | 160.03 mm |
| 有效移动质量 / 黏性阻尼 | 6.24 kg / 2.05 N·s/m |
| 训练视觉开度 RMSE | 0.228 mm |
| 新动作，同 Astribot 指令，RMSE / 最大误差 | 0.569 / 0.808 mm |
| 新动作，同实际接触力，RMSE / 最大误差 | 2.500 / 3.821 mm |

新动作验证是 **1 段 6 秒连续轨迹、60 个片段**，不是 60 次独立试验。判据在冻结时设定：RMSE < 5 mm，最大误差 < 15 mm。B 只在开始时用机器人本体感知与相机开度初始化，之后没有用 A 的状态重置 B。

- [相同机械臂指令 A/B 视频](experiments/drawer_open/reference_run/report/astribot_AB_same_commands_HD.mp4)
- [完整头部探索视频](experiments/drawer_open/reference_run/report/astribot_head_exploration_HD.mp4)
- [冻结记录](experiments/drawer_open/reference_run/twin/FROZEN.json)
- [同指令指标](experiments/drawer_open/reference_run/analysis/heldout_robot_metrics.json)
- [同力输入指标](experiments/drawer_open/reference_run/analysis/heldout_force_metrics.json)

![训练与冻结后验证曲线](experiments/drawer_open/reference_run/report/validation_curves.png)

## 原始 A 与独立 B 的边界

- `assets/metaworld/` 是**原始 A 资产**，只允许环境加载器使用。加载依赖在此次整理时按文件引用收集，不用于反推孪生参数。
- `reference_run/twin/drawer_twin.xml` 是**独立 B**，由可见平面、几何补全和交互辨识生成，不引用原物体资产。
- 重建输入是头部 RGB-D、相机标定、机器人本体感知、触觉与工具接触合力；没有以原物体的关节状态、限位、质量或阻尼真值拟合。
- 这属于独立进程和白名单接口的工作流程边界，不是操作系统强制隔离；仓库发布原始资产也不意味着学习端可读取其物理参数。

本实验替换原 Sawyer 为 Astribot，使用固定公共摆放，不运行 Meta-World 基准的奖励/成功率评估。机器人自碰撞关闭，保留机器人与物体接触。A 中没有物体状态写入、外力注入或抓取焊接；B 的同接触力验证使用广义力重放，这是一个单独的测试条件。

RGB-D 和接触载荷为理想仿真传感器，未添加现实噪声。本机渲染曾提示 OpenGL 深度精度限制。隐藏底面/背面、部分壁厚和旋转惯量采用近似，摩擦没有单独辨识。亚毫米预测误差不代表现实硬件精度或全部隐藏参数恢复。完整端点来自探索，冻结后新轨迹仅覆盖约 0–137 mm。

## 资产来源

见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。仓库没有把第三方资产重新声明为统一许可证。
