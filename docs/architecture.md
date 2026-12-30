# PiPER 视觉伺服系统架构与调参参考

2026-12-30 · 项目根目录 `/home/fec/piper-vision-servo` · [操作教程](../TUTORIAL.md) · [手眼与几何](calibration.md) · [实验记录](WORKLOG_PBVS_REAL.md)

项目包含两条清晰主线：**Gazebo 仿真（ROS 域 74）** 与 **实机实时追踪（ROS 域 76）**，二者共享运动学、PBVS 运动估计与受限速度求解核心。实机采用单入口脚本与轻量化护栏，无冗余签批锁存壳。

![PiPER 仿真与实机视觉伺服流程图](piper-flow.png)

## 1. 运行入口总览

| 目的 | 入口 | 说明 |
|---|---|---|
| 交互式仿真面板 | [simulation.sh](../scripts/simulation.sh) `panel` | Gazebo 可交互六自由度目标面板（域 74） |
| 仿真动态 / 连续验收 | 同一脚本的 `auto` / `accept` / `probe` / `constant` | 动态测试或 30 次连续验收 |
| 离线全量回归 | [check_algorithm.sh](../scripts/check_algorithm.sh) | 视觉冒烟 + `pytest` 单元测试（24 项）+ 域 98 隔离 ROS 闭环 |
| 实机离线自检 / 干跑 | [start_live_track.sh](../scripts/start_live_track.sh) `--check` / `--dry-run` | 离线核对配置或现场仅抬臂识别不追踪 |
| 实机动态追踪（已验证） | [start_live_track.sh](../scripts/start_live_track.sh) | 60 Hz 纯 RGB 视觉（四色板 RTX 3060 CUDA 防误检 / ArUco 582）+ 50 Hz 纯比例无摇晃解耦追踪 + 100 Hz 轻量 CAN 护栏桥接 |
| 实机一键回就绪位 | [go_ready.sh](../scripts/go_ready.sh) | 平滑回到居中就绪位 `[0, 1.0, -0.95, 0, 0.65, 0]`，已使能重连不掉臂 |
| 高精度手眼标定 | [start_handeye_calib.sh](../scripts/start_handeye_calib.sh) | 手动只读拖动或 `--auto` 使能球面轨迹采集 + 多求解器 / `BUNDLE_LM` / `JOINT_OFFSET_LM` 零偏补偿求解 |

## 2. 数据流：从图像到关节指令

```text
# 1. Gazebo 仿真（域 74）
Gazebo 相机 + TF + 仿真关节 → pbvs.py / Servo
    → 目标观测 → 共享跟随算法 (tracking.py / dynamic.py) → JointTrajectory → 虚拟机械臂

# 2. 实机实时追踪（域 76，start_live_track.sh）
D435 (60 Hz RGB) → pbvs_live_vision (CUDA/OpenVINO/CPU 四色防误检 | ArUco 582) → /vision/target_pose_camera ─┐
PiPER CAN ↔ pbvs_live_bridge (100 Hz) → /pbvs/live/measured_joints ─────────────────────────────────────────────┼→ pbvs_live_track (50 Hz 无杠杆解耦 / Alignment)
                                                                                                                └→ /pbvs/live/joint_cmd → pbvs_live_bridge → SDK → CAN
```

当前目标为末端法兰 / 工具中心在目标板前方非接触悬停对准，未实现接触插入或夹爪动作。

## 3. 核心源码索引

| 源码 | 职责 |
|---|---|
| [tracking.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/tracking.py) | `observe` 滤波、`rotation_count` 大角度确认、`periodic_motion` / `fit_motion` 拟合、`tracking_twist` 速度计算、`limit_norm` 限幅 |
| [dynamic.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/dynamic.py) | `local_motion` 短时运动估计、`ReversalPredictor` 周期/往返预测、`reversal_deadline`、`bounded_velocity` 有界最小二乘逆解 |
| [alignment.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/alignment.py) | 曝光时刻正运动学与手眼映射的动态 `Alignment` 控制器（`--controller dynamic` 可选） |
| [kinematics.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/kinematics.py)、[handeye_loader.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/handeye_loader.py)、[controller_limits.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/controller_limits.py) | PiPER 正运动学（`pre_1_6_3` 对应实机 `S-V1.5-8`，`current` 对应 `S-V1.6-3+`）、雅可比矩阵、TCP 偏置、手眼矩阵加载与限位解析 |
| [live_vision.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_vision.py) | 60 Hz 纯 RGB 视觉前端：四色板自动优先 RTX 3060 CUDA + Top-6 多候选四色 HSV 与黑底中心校验防误检；ArUco 582 亚像素检测与 `2.2 px` 防翻解门控；`--show` 实时标注 |
| [live_track.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_track.py) | 50 Hz 实机控制节点：默认无杠杆解耦 PBVS（相机系纯比例 XY/Z 分离增益 + 位置优先有界最小二乘逆解），丢目标平滑减速 `HOLD` 与重现自动恢复 |
| [live_bridge.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_bridge.py) | 100 Hz 轻量 CAN 桥接：允许从自然待机位（含 `J2 ≈ -2°`、`J3 ≈ +4°`）退出示教并余弦抬臂至 `READY_POSE`，已使能且在 `CAN_CTRL` 时跳过 `MotionCtrl_1` 防掉臂；独占文件锁 `/tmp/piper-pbvs-owner.lock`、软限位/单步/超前量/工作空间护栏，不碰 `/joint_states` |
| [handeye_calib.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/handeye_calib.py) | 只读/自动球面轨迹手眼标定与 `TSAI/PARK/HORAUD/ANDREFF/DANIILIDIS/BUNDLE_LM/JOINT_OFFSET_LM` 求解 |
| [pbvs.py](../piper_ws/pbvs_sim/pbvs.py)、[detector.py](../piper_ws/pbvs_sim/detector.py)、[board_pose.py](../piper_ws/pbvs_sim/board_pose.py) | Gazebo 伺服、四色检测与 PnP 位姿解算核心 |
| [target_motion.py](../piper_ws/pbvs_sim/target_motion.py)、[target_panel.py](../piper_ws/pbvs_sim/target_panel.py)、[evaluate.py](../piper_ws/pbvs_sim/evaluate.py)、[accept.py](../tests/regression/accept.py) | 仿真轨迹、交互面板与任务书验收评分脚本 |

## 4. 坐标系映射与数据契约

坐标变换按右乘顺序作用：`基座←目标 = (基座←法兰) × (法兰←相机光学系) × (相机光学系←目标)`。实机读取 [piper_d435_eih.calib](../handeye_ws/calibrations/piper_d435_eih.calib)，Gazebo 独立使用 [sim_mount.calib](../piper_ws/pbvs_sim/sim_mount.calib)。

| 话题 | 类型 | 用途 |
|---|---|---|
| 域 74 `/joint_states`、`/arm_controller/joint_trajectory` | `JointState`、`JointTrajectory` | Gazebo 仿真实测反馈与 60 ms 前瞻轨迹指令 |
| 域 74 `/pbvs/camera/image_raw`、`camera_info` | `Image`、`CameraInfo` | 仿真腕部相机 |
| 域 76 `/vision/target_pose_camera`、`/vision/annotated_image` | `PoseStamped`、`Image` | 实机 60 Hz 相机系目标位姿与标注画面 |
| 域 76 `/pbvs/live/measured_joints`、`/pbvs/live/joint_cmd` | `JointState` | 实机专用 100 Hz 反馈与 50 Hz 关节指令（严禁与 `/joint_states` 混用） |
| 域 76 `/pbvs/live/status` | `String` (JSON) | 实时追踪状态、误差估计、目标可见性与限幅告警 |

## 5. 实机已验证调参表（start_live_track.sh）

| 参数 / 项 | 实机验证推荐值 | 作用与调优说明 |
|---|---|---|
| 视觉分辨率与帧率 | `640×480 @ 60 Hz` 纯 RGB（默认不启深度） | 规避 D435 开启对齐深度时 USB 带宽或流启动异常导致掉至 ~5 Hz；仅在确需深度校验时传 `--with-depth` |
| 四色板推理后端 | 自动优先 `piper_ws/pbvs_sim/runtime/ort-gpu` (CUDA) → OpenVINO → CPU | RTX 3060 CUDA 单帧约 4–5 ms，实测满 59.5–60.0 Hz |
| 四色板防误检 | Top-6 NMS 候选 + 严格 R/G/B/Y HSV 质心 + 中心黑底校验 | 彻底消除深色背景（如办公椅）误锁 |
| ArUco 防翻解 | `DICT_ARUCO_ORIGINAL` ID 582，重投影门控 `2.2 px` | 抑制局部遮挡或大倾角导致的 PnP 偶发翻解跳变 |
| 板尺寸 `--width-mm / --height-mm` | 四色板 `114 / 80` mm，ArUco 582 `50 / 50` mm | 决定 PnP 绝对尺度；更换实板后须游标卡尺复尺 |
| `--align` 与 `--tcp-z` | `--align tcp --tcp-z 0.0`（裸法兰）；装夹爪/销钉按实测填（模型参考 `0.1358`） | `tcp` 对准末端工具/法兰，`camera` 对准相机光心 |
| `--standoff` | 四色板 `0.40 m`；ArUco 582 裸法兰 `0.38 m`（装 135.8 mm 夹爪时可用 `0.25–0.29 m`） | 相机装在法兰上方 50 mm，裸法兰 `0.38–0.40 m` 时底边视野余量充足，向下追踪不易掉出画面 |
| `--controller` | `decoupled`（默认），可选 `smooth` / `dynamic` | `decoupled` 采用相机系纯比例 XY/Z 分离增益（横向 `1.40–2.55` 含底边向下 `1.18×` 增强、光轴深度 `1.20–1.95`，无速度前馈正反馈），兼顾向下响应与零前后摇晃 |
| `--speed-profile` | `slow` / `dynamic` | `dynamic` 档采用位置优先有界最小二乘逆解（权重 `[1,1,1,0.11,0.11,0.11]`、`max_v = 0.22 m/s`、`max_lin_acc = 1.1 m/s²`、`max_ddq = 6.5·dt`），解决向下移动时 J3 滞后 |
| 桥接护栏 | 软限位余量 `0.03 rad`、单步 `0.06 rad`、超前量 `0.16 rad`、最低高度 `0.05 m`、最大半径 `0.72 m` | 丢目标平滑减速 `HOLD`，重现自动恢复；`go_ready.sh` 自适应时长平滑回居中就绪位 |

## 6. Gazebo 仿真核心参数（scripts/simulation.sh）

| 参数与位置 | 现值 | 说明 |
|---|---|---|
| `PBVS_RENDERER`、`PBVS_BACKEND` | `nvidia`、`cuda` | 无 CUDA 时改用 `system`、`cpu` |
| `PBVS_TRANSPORT` / `PBVS_LEAD` | `shm` / `0.022 s` | 使用 `panel_transport.xml` 降低帧龄，叠加预测提前量 |
| `pbvs.py` 自动仿真 | 位置增益 11（反向短时 20）、姿态增益 3、线速上限 0.18 m/s、角速 0.75 rad/s | 60 ms 轨迹窗口，配合 `ReversalPredictor`（0.36 s 直线拟合 + 6 s 折返历史） |
| `pbvs.py` 面板模式 | 姿态权重 0.26、阻尼 0.003、关节限速 1.1 rad/s、加速度 4 rad/s² | 配合 `PanelFilter` 与角速度预测；逆解保留 0.08 rad 余量并避开 J5 零位 |
