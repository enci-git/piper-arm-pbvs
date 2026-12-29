# PiPER 眼在手视觉伺服

Gazebo 和实机 alignment 共用 tracking.py 与 dynamic.py。实机支持四色板和 ArUco 582，已通过 [start_live_track.sh](scripts/start_live_track.sh) 完成 60 Hz 视觉与 50 Hz 柔顺解耦实机动态追踪验证。见[架构、算法差异与许可流程](docs/architecture.md)。**严格许可壳（`pbvs_runtime control`）、高精度手眼/TCP 复标及任务书实机定量验收（含 30 次连续对准与 0.1 m/s 实测）仍在推进中。**

## [完整操作教程](TUTORIAL.md)

[离线测试](TUTORIAL.md#offline) · [Gazebo 与连续 30 次实验](TUTORIAL.md#gazebo) · [实机分终端步骤](TUTORIAL.md#robot) · [录包回放](TUTORIAL.md#data) · [手眼标定](TUTORIAL.md#calib) · [模型训练](TUTORIAL.md#model)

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
| Simulation | scripts/simulation.sh | ROS 域 74，Gazebo JointTrajectory |
| Hardware Live Track | [start_live_track.sh](scripts/start_live_track.sh) | 域 76，60 Hz 纯 RGB（四色板 RTX 3060 CUDA 防误检 / ArUco 582）+ 50 Hz 柔顺解耦实机追踪；[go_ready.sh](scripts/go_ready.sh) 一键回就绪位 |
| Hardware Readonly | pbvs_runtime readonly | 域 76，仅消费观测并输出状态。硬件接收器 receive 单独启动 |
| Hardware Shadow | [start_shadow.sh](scripts/start_shadow.sh) | 域 76，默认 ArUco 582，四色板加 `--profile color`。候选只写 JSONL |
| Hardware Control | [start_control.sh](scripts/start_control.sh) | 严格隔离安全壳，仅经现场许可与口令确认后运行 |

不要同时运行旧驱动和新入口，不要把 /joint_states 桥接到硬件。旧版硬件 launch 已退役。历史手眼记录不能直接用于换机后的 D435。

## 技术资料

- [系统架构](docs/architecture.md) · [参数表](docs/parameter_tuning.md) · [故障排查](docs/troubleshooting.md)
- [安全与复位](docs/safety.md) · [坐标系和工具](docs/calibration.md) · [第三方来源](THIRD_PARTY.md)
- [实验摘要](docs/WORKLOG_PBVS_REAL.md) · [居中相机验收](docs/regression/accept-20261216.txt) · [六自由度面板结果](docs/regression/probe-20261216.txt)
