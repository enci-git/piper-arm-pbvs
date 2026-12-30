# PiPER 眼在手视觉伺服

Gazebo 仿真与实机共用 `tracking.py`、`dynamic.py`、`alignment.py` 与 `kinematics.py` 核心。实机通过 [start_live_track.sh](scripts/start_live_track.sh) 支持四色板与 ArUco 582 的 60 Hz 纯 RGB 视觉与 50 Hz 柔顺解耦动态追踪，已完成实机动态跟随与 27 组棋盘格手眼重标验证；[go_ready.sh](scripts/go_ready.sh) 支持一键平滑回就绪位，[start_handeye_calib.sh](scripts/start_handeye_calib.sh) 支持高精度手眼标定。

## [完整操作教程](TUTORIAL.md)

[环境构建](TUTORIAL.md#setup) · [离线测试](TUTORIAL.md#offline) · [Gazebo 仿真](TUTORIAL.md#gazebo) · [实机追踪](TUTORIAL.md#robot) · [录包回放](TUTORIAL.md#data) · [手眼标定](TUTORIAL.md#calib) · [模型训练](TUTORIAL.md#model) · [故障排查](TUTORIAL.md#debug)

Ubuntu 22.04、ROS 2 Humble、Python 3.10。已有环境在新终端执行以下命令即可体验仿真：

```bash
cd /home/fec/piper-vision-servo
./scripts/build_runtime.sh
./scripts/simulation.sh panel
```

| 模式 | 入口 | 输出与说明 |
|---|---|---|
| Gazebo 仿真 | [scripts/simulation.sh](scripts/simulation.sh) | ROS 域 74，Gazebo JointTrajectory（`panel` / `auto` / `accept` / `probe` / `constant`） |
| 实机动态追踪 | [scripts/start_live_track.sh](scripts/start_live_track.sh) | ROS 域 76，60 Hz 纯 RGB（四色板 RTX 3060 CUDA 防误检 / ArUco 582）+ 50 Hz 纯比例无摇晃解耦追踪 + 100 Hz 轻量 CAN 护栏桥接 |
| 实机回就绪位 | [scripts/go_ready.sh](scripts/go_ready.sh) | 平滑回到居中就绪位 `[0, 1.0, -0.95, 0, 0.65, 0]`，已使能重连不掉臂 |
| 高精度手眼标定 | [scripts/start_handeye_calib.sh](scripts/start_handeye_calib.sh) | ROS 域 76，支持手动只读拖动与 `--auto` 使能球面轨迹自动采集，`pre_1_6_3` 正运动学 + `BUNDLE_LM` / `JOINT_OFFSET_LM` 求解 |

不要同时运行多个 CAN 主站，也不要把 `/joint_states` 桥接到实机。

## 项目文档索引

- [完整操作教程与故障排查](TUTORIAL.md)
- [系统架构、数据契约与调参手册](docs/architecture.md)
- [手眼标定、TCP 与目标几何说明](docs/calibration.md)
- [实验记录与验收进展](docs/WORKLOG_PBVS_REAL.md) · [居中相机仿真验收](docs/regression/accept-20261216.txt) · [六自由度面板回归](docs/regression/probe-20261216.txt)
- [第三方源码与许可](THIRD_PARTY.md)
