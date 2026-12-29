# PiPER 眼在手视觉伺服

Gazebo 仿真与实机共用 `tracking.py`、`dynamic.py`、`alignment.py` 与 `kinematics.py` 核心。实机通过 [start_live_track.sh](scripts/start_live_track.sh) 支持四色板与 ArUco 582 的 60 Hz 纯 RGB 视觉与 50 Hz 柔顺解耦动态追踪（已实机验证）；[go_ready.sh](scripts/go_ready.sh) 支持一键平滑回就绪位。见[系统架构](docs/architecture.md)。

## [完整操作教程](TUTORIAL.md)

[离线测试](TUTORIAL.md#offline) · [Gazebo 与连续 30 次实验](TUTORIAL.md#gazebo) · [实机追踪步骤](TUTORIAL.md#robot) · [录包回放](TUTORIAL.md#data) · [手眼标定](TUTORIAL.md#calib) · [模型训练](TUTORIAL.md#model)

Ubuntu 22.04、ROS 2 Humble、Python 3.10。已有环境在新终端执行以下命令。

```bash
cd /home/fec/piper-vision-servo
./scripts/build_runtime.sh
./scripts/simulation.sh panel
```

方向键平移，Q/E 调深度，W/S、A/D、Z/X 分别绕 X、Y、Z 轴旋转。按 R 回中，空格停止目标。可选水平往返、圆形、旋转和复合轨迹。面板会检查悬停位姿是否可达，显示 TCP 位置和姿态误差。关闭面板退出本次仿真。

仿真要求可用桌面；默认 NVIDIA 渲染和 CUDA。CPU 路线、自动实验与图像查看见[仿真手册](TUTORIAL.md#gazebo)。新机先读[安装说明](TUTORIAL.md#setup)。

| 模式 | 入口 | 输出边界 |
|---|---|---|
| Gazebo 仿真 | [scripts/simulation.sh](scripts/simulation.sh) | ROS 域 74，Gazebo JointTrajectory（panel / auto / accept / probe / constant） |
| 实机动态追踪 | [scripts/start_live_track.sh](scripts/start_live_track.sh) | ROS 域 76，60 Hz 纯 RGB（四色板 RTX 3060 CUDA 防误检 / ArUco 582）+ 50 Hz 柔顺解耦实机追踪 + 100 Hz 轻量 CAN 护栏桥接 |
| 实机回就绪位 | [scripts/go_ready.sh](scripts/go_ready.sh) | 平滑回到居中就绪位 `[0, 1.0, -0.95, 0, 0.65, 0]`，已使能重连不掉臂 |
| 高精度手眼标定 | [scripts/start_handeye_calib.sh](scripts/start_handeye_calib.sh) | ROS 域 76，严格只读 CAN（不使能不发运动指令）+ `pre_1_6_3` 正运动学 + 1280×720 棋盘格可视化采集 + 2D 重投影联合优化（Bundle LM） |

不要同时运行多个 CAN 主站或把 `/joint_states` 桥接到实机。旧版硬件 launch 与早期繁琐的许可锁存壳已清理。

## 技术资料

- [系统架构](docs/architecture.md) · [参数与调优](docs/parameter_tuning.md) · [故障排查](docs/troubleshooting.md)
- [坐标系和工具](docs/calibration.md) · [第三方来源](THIRD_PARTY.md)
- [实验摘要](docs/WORKLOG_PBVS_REAL.md) · [居中相机验收](docs/regression/accept-20261216.txt) · [六自由度面板结果](docs/regression/probe-20261216.txt)
