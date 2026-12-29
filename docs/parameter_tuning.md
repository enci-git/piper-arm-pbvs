# 参数与调优手册

本文汇总 Gazebo 仿真与实机实用追踪（[start_live_track.sh](../scripts/start_live_track.sh)）的关键参数与调优经验。每次调参建议只改一组相关变量，并保留日志与原始记录便于对比。

## 1. 实机实用追踪参数（start_live_track.sh / live_*）

实机通过命令行显式配置，核心模块为 [live_vision.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_vision.py)、[live_track.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_track.py) 和 [live_bridge.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_bridge.py)。

| 参数 / 项 | 默认 / 实机验证值 | 说明与调优经验 |
|---|---|---|
| 视觉采集分辨率与帧率 | `640×480 @ 60 Hz` 纯 RGB（默认不启深度） | 规避 D435 开启对齐深度时 USB 带宽或流启动异常导致掉至 ~5 Hz；仅在需要深度校验时传 `--with-depth` |
| 四色板推理后端 | 自动优先 `piper_ws/pbvs_sim/runtime/ort-gpu` (CUDA) → OpenVINO → CPU | RTX 3060 CUDA 单帧约 5 ms，实测满 59.5–59.9 Hz；纯 CPU 易引入卡顿 |
| 四色板防误检 | Top-6 NMS 候选 + 严格四色 R/G/B/Y HSV 质心 + 中心暗色背景检验 | 消除办公椅等深色背景误锁；配合 `--show` 实时确认绿框与四色圆点 |
| 板尺寸 `--width-mm / --height-mm` | 四色板 `114 / 80` mm，ArUco 582 `50 / 50` mm | 决定 PnP 绝对尺度，更换实板后须用游标卡尺实测中心距 |
| `--align` 与 `--tcp-z` | `--align tcp --tcp-z 0.0`（裸法兰）；装夹爪/销钉按实测填写（模型参考 `0.1358`） | `tcp` 对准末端工具/法兰，`camera` 对准相机光心 |
| `--standoff` | 四色板 `0.40 m`，ArUco 582 裸法兰建议 `0.38 m`（装 135.8 mm 夹爪/销钉时可用 `0.25–0.29 m`） | 相机装在法兰上方 50 mm，裸法兰悬停在 `0.38–0.40 m` 时底部视野余量充足，向下追踪不易出视野 |
| `--controller` | `decoupled`（默认），可选 `smooth` / `dynamic` | `decoupled` 为纯比例无杠杆解耦控制（相机系横向 `kp=1.40–2.55` 含底边增强、光轴深度过阻尼 `kp=1.20–1.95`、无速度前馈正反馈），兼顾向下响应与零前后摇晃；`dynamic` 接入共享 `Alignment` |
| `--speed-profile` | `slow` / `dynamic` | `dynamic` 档采用位置优先加权有界最小二乘（权重 `[1,1,1,0.11,0.11,0.11]`、`max_v = 0.22 m/s`、`max_lin_acc = 1.1 m/s²`、`max_ddq = 6.5·dt`），解决目标向下移动时 J3 加速度受限导致的跟随滞后 |
| 丢目标与护栏 | 丢目标平滑减速原地 `HOLD`；软限位余量 `0.03 rad`、单步上限 `0.06 rad`、超前量上限 `0.16 rad`、最低高度 `0.05 m`、最大半径 `0.72 m` | 目标重现后自动平滑恢复跟踪；已使能且在 `CAN_CTRL` 下重连时自动跳过 `MotionCtrl_1` 防止掉臂 |
| 回就绪位 | `./scripts/go_ready.sh` 回 `[0, 1.0, -0.95, 0, 0.65, 0]` | 按当前姿态与就绪位最大角差自适应计算平滑插值时长 |

## 2. Gazebo 仿真参数（scripts/simulation.sh / pbvs_sim）

| 参数与位置 | 单位和现值 | 作用与检验 |
|---|---|---|
| `PBVS_RENDERER`、`PBVS_BACKEND` | `nvidia`、`cuda` | 渲染与推理后端分开选择；无 CUDA 时改用 `system`、`cpu` |
| `PBVS_TRANSPORT` | `shm` 或 `default` | 默认启用 `panel_transport.xml` 的 SHM 和本地 UDP 以降低图像帧龄 |
| `PBVS_LEAD` | `0.022 s`（范围 0–0.12） | 叠加实际帧龄的预测提前量；不可用过大提前量掩盖断帧 |
| `target_panel.py` `LIMIT`、`ANGLES` | ±[400, 300, 350] mm、±[45, 60, 160]° | 面板输入上限；逆解额外保留 0.08 rad 关节余量，避开 J5 零位附近 |
| `dynamic.py` `ReversalPredictor` | 0.36 s 直线拟合，最多 6 s 折返点历史 | 判别静止、周期与直线运动，供自动仿真与 `Alignment` 共用 |
| `pbvs.py` 自动仿真增益 | 位置增益 11（反向短时 20）、姿态增益 3、线速上限 0.18 m/s、角速上限 0.75 rad/s | 60 ms 轨迹前瞻窗口；用 `accept` 与 `constant` 分别检验正弦与匀速往返 |
| `pbvs.py` 面板模式 | 姿态权重 0.26、阻尼 0.003、关节限速 1.1 rad/s、加速度上限 4 rad/s² | 配合 `PanelFilter` 与角速度预测；用 `probe` / `range` 检验复合轨迹精度 |

## 3. 相机与手眼标定参数

- 实机手眼文件：[handeye_ws/calibrations/piper_d435_eih.calib](../handeye_ws/calibrations/piper_d435_eih.calib)（2026-12-29 基于 `pre_1_6_3` 正运动学、27 组 11×8@15 mm 棋盘格与 `JOINT_OFFSET_LM` 零偏补偿求解：`xyz = [-50.21, +30.97, +62.02] mm`、`rpy = [+0.41°, +0.84°, -89.94°]`，`rot_rms = 0.60°`）。
- 仿真固定安装：[piper_ws/pbvs_sim/sim_mount.calib](../piper_ws/pbvs_sim/sim_mount.calib)，与实机标定解耦。
- 导出检测模型：`piper_ws/runtime/vision/best.onnx`（由 `./scripts/build_runtime.sh` 同步自 `piper_ws/pbvs_sim/`）。
