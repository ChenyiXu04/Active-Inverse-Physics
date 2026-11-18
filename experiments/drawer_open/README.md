# drawer-open 实验

完整使用说明见 [仓库 README](../../README.md)。

- `config.py`：仓库内资源定位、`DRAWER_RUN_DIR` 和 `DRAWER_PORT`。
- `service/loader.py`、`service/server.py`：原始环境的装配与相机/机器人接口；私有编译场景只在运行输出中生成。
- `client.py`、`act.py`、`sequence.py`：机器人调用工具。
- `perception.py`、`measure.py`：头部 RGB-D 点云与面板观测。
- `collect_dynamics.py`、`fit_dynamics.py`：交互采集和有效动力参数拟合。
- `build_twin.py`：独立几何生成和参数冻结。
- `validate_force.py`、`validate_robot.py`：同力输入/同机械臂指令测试。
- `run_experiment.py`：从空目录执行完整记录流程。
- `reference_run/`：必要参考数据与原冻结 B。只保留 4 组完整 RGB-D，其余视觉位移在训练/验证 JSON 中；全量图像重新运行可生成。

`run_experiment.py` 使用原实验中从视觉决定的抓取位姿和观察区域，属于实验复现，而非新物体的通用探索策略。

运行新实验时不要将输出指向 `reference_run`；服务发现已有机器人日志会拒绝覆盖。生成视频需要 `ffmpeg`，B 机械臂复验需要可用的 MuJoCo 图形渲染环境。
