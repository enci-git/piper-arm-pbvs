# PiPER 视觉伺服系统架构

2026-12-29 · 项目根目录 `/home/fec/piper-vision-servo` · [操作教程](../TUTORIAL.md) · [调参手册](parameter_tuning.md) · [故障排查](troubleshooting.md)

项目包含两条清晰主线：**Gazebo 仿真（ROS 域 74）** 与 **实机实时追踪（ROS 域 76）**，二者共享运动学、PBVS 运动估计与受限速度求解核心。早期过度繁琐的许可签批与 `stop.lock` 锁存壳（`pbvs_runtime` / `safety/` / `hardware_backend/`）已移除，实机统一采用轻量化实用护栏与单入口启动。

![PiPER 仿真与实机视觉伺服流程图](piper-flow.png)

## 1. 从哪里启动

在项目根目录选择一个入口。仿真域为 74，实机域为 76，不要跨域桥接。

| 目的 | 入口 | 结果 |
|---|---|---|
| 手动移动仿真目标 | [simulation.sh](../scripts/simulation.sh) `panel` | 可交互的 Gazebo 面板 |
| 自动跟随或连续验收 | 同一脚本的 `auto` / `accept` / `probe` / `constant` | 动态测试或任务书 30 次验收 |
| 离线全量回归 | [check_algorithm.sh](../scripts/check_algorithm.sh) | 视觉冒烟 + `pytest` 单元测试 + 域 98 隔离 ROS 闭环 |
| 实机离线自检 / 干跑 | [start_live_track.sh](../scripts/start_live_track.sh) `--check` / `--dry-run` | 离线核对配置或现场仅抬臂识别不追踪 |
| 实机实时追踪（已验证） | [start_live_track.sh](../scripts/start_live_track.sh) | 60 Hz 纯 RGB 视觉（四色板 RTX 3060 CUDA 防误检 / ArUco 582）+ 50 Hz 柔顺解耦控制 + 100 Hz 轻量 CAN 护栏桥接 |
| 实机一键回就绪位 | [go_ready.sh](../scripts/go_ready.sh) | 平滑回到就绪位 `[0, 1.0, -0.95, 0, 0.65, 0]`，已使能重连不掉臂 |

## 2. 数据流：一帧图像如何变成关节目标

```text
# 1. Gazebo 仿真（域 74）
Gazebo 相机 + TF + 仿真关节 → pbvs.py / Servo
    → 目标观测 → 共享跟随算法 (tracking.py / dynamic.py) → JointTrajectory → 虚拟机械臂

# 2. 实机实时追踪（域 76，start_live_track.sh）
D435 (60 Hz RGB) → pbvs_live_vision (CUDA/OpenVINO/CPU 四色防误检 | ArUco 582) → /vision/target_pose_camera ─┐
PiPER CAN ↔ pbvs_live_bridge (100 Hz) → /pbvs/live/measured_joints ─────────────────────────────────────────────┼→ pbvs_live_track (50 Hz 无杠杆解耦 / Alignment)
                                                                                                                └→ /pbvs/live/joint_cmd → pbvs_live_bridge → SDK → CAN
```

当前目标为末端法兰/工具中心在目标板前方非接触悬停对准，未实现接触插入或夹爪动作。

## 3. 核心源码索引

| 源码 | 职责 |
|---|---|
| [tracking.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/tracking.py) | `observe` 滤波、`rotation_count` 确认大角度变化、`periodic_motion` / `fit_motion` 拟合、`tracking_twist` 计算速度、`limit_norm` 限幅 |
| [dynamic.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/dynamic.py) | `local_motion` 短时运动估计、`ReversalPredictor` 周期/往返预测、`reversal_deadline`、`bounded_velocity` 有界最小二乘关节速度求解 |
| [alignment.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/alignment.py) | 基于曝光时刻正运动学与手眼矩阵的动态 `Alignment` 控制器（`--controller dynamic` 可选） |
| [kinematics.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/kinematics.py)、[handeye_loader.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/handeye_loader.py)、[controller_limits.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/controller_limits.py) | PiPER 正运动学（支持 `pre_1_6_3` 与 `current` 固件模型）、雅可比矩阵、TCP 偏置、手眼矩阵加载与限位解析 |
| [live_vision.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_vision.py) | 60 Hz 纯 RGB 实时视觉前端，规避 D435 对齐深度流瓶颈；四色板自动优先 RTX 3060 CUDA + Top-6 多候选四色 HSV 与黑底中心防误检；ArUco 582 亚像素检测；`--show` 实时可视化 |
| [live_track.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_track.py) | 50 Hz 实机控制节点，默认无杠杆解耦 PBVS（抑制 PnP 倾角抖动经悬停距离放大），支持 `--align tcp --tcp-z` 与 `--align camera`、位置优先有界最小二乘逆解、丢目标平滑减速 `HOLD` 与重现自动恢复 |
| [live_bridge.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_bridge.py) | 100 Hz 轻量 CAN 桥接：允许从自然待机位（含 `J2 ≈ -2°`、`J3 ≈ +4°`）退出示教并余弦抬臂至 `READY_POSE`，已使能且在 `CAN_CTRL` 时跳过 `MotionCtrl_1` 防掉臂；提供独占文件锁 `/tmp/piper-pbvs-owner.lock`、软关节限位、单步跳变、超前量与工作空间护栏，不碰 `/joint_states` |
| [pbvs.py](../piper_ws/pbvs_sim/pbvs.py)、[detector.py](../piper_ws/pbvs_sim/detector.py)、[board_pose.py](../piper_ws/pbvs_sim/board_pose.py) | Gazebo 伺服、四色检测与 PnP 位姿解算核心 |
| [target_motion.py](../piper_ws/pbvs_sim/target_motion.py)、[target_panel.py](../piper_ws/pbvs_sim/target_panel.py)、[evaluate.py](../piper_ws/pbvs_sim/evaluate.py)、[accept.py](../tests/regression/accept.py) | 仿真测试轨迹、交互面板与验收评分脚本 |

## 4. 坐标系映射

坐标变换按右乘顺序作用：

```text
基座←目标 = (基座←法兰) × (法兰←相机光学系) × (相机光学系←目标)
```

实机默认读取 [handeye_ws/calibrations/piper_d435_eih.calib](../handeye_ws/calibrations/piper_d435_eih.calib)，Gazebo 仿真独立使用 [sim_mount.calib](../piper_ws/pbvs_sim/sim_mount.calib)，互不影响。

## 5. 数据契约

| 话题 | 类型 | 用途 |
|---|---|---|
| 域 74 `/joint_states`、`/arm_controller/joint_trajectory` | `JointState`、`JointTrajectory` | Gazebo 仿真实测反馈与 60 ms 前瞻轨迹指令 |
| 域 74 `/pbvs/camera/image_raw`、`camera_info` | `Image`、`CameraInfo` | 仿真腕部相机 |
| 域 76 `/vision/target_pose_camera`、`/vision/annotated_image` | `PoseStamped`、`Image` | 实机 60 Hz 相机系目标位姿与标注画面 |
| 域 76 `/pbvs/live/measured_joints`、`/pbvs/live/joint_cmd` | `JointState` | 实机专用 100 Hz 反馈与 50 Hz 关节指令（严禁与 `/joint_states` 混用） |
| 域 76 `/pbvs/live/status` | `String` (JSON) | 实时追踪状态、误差估计、目标可见性与限幅告警 |

## 6. 当前进度与下一步

- **仿真**：`sim-20261226-accept-30of30` 通过连续 30/30 验收，动态均值 1.823 mm。
- **实机**：已完成 ArUco 582 与四色板双目标的 60 Hz 视觉 + 50 Hz 末端法兰无杠杆解耦动态追踪（RTX 3060 CUDA 59.5–59.9 Hz，零误检、0 告警），并已完成基于 `pre_1_6_3` 正运动学与 27 组棋盘格的 `JOINT_OFFSET_LM` 手眼重标（`rpy = [+0.41°, +0.84°, -89.94°]`，`rot_rms = 0.60°`）。
- **下一步**：安装实际销钉/夹爪并精标 `tcp_z`，补齐实机静态 < 5 mm / < 5°、±15° 收敛 ≤ 3 s、0.1 m/s 跟随与连续 30 次对准定量实验数据。
