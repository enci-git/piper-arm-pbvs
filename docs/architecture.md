# PiPER 视觉伺服系统｜仿真、实机与运动许可

2026-12-29 · 项目根目录 `/home/fec/piper-vision-servo` · [操作教程](../TUTORIAL.md) · [调参手册](parameter_tuning.md) · [现场清单](site-readiness.md) · [停止与复位](safety.md)

自动仿真与实机共用运动预测、PBVS 速度计算和受限关节求解。两边分别处理图像、运动学、控制周期和输出。实机目前提供两条路径：一条是已实机验证的轻量实用追踪栈（`start_live_track.sh`：`pbvs_live_vision` + `pbvs_live_track` + `pbvs_live_bridge`），用于 60 Hz 纯 RGB 视觉与 50 Hz 柔顺无杠杆解耦实机对准/动态跟随；另一条是带独立许可与停止锁存的严格安全壳（`pbvs_runtime`：`shadow` / `control`）。

![PiPER 仿真与实机视觉伺服流程图](piper-flow.png)

## 1. 从哪里启动

在项目根目录选择一个入口。仿真域为 74，实机域为 76。不要跨域桥接命令。

| 目的 | 入口 | 结果 |
|---|---|---|
| 手动移动仿真目标 | [simulation.sh](../scripts/simulation.sh) `panel` | 可交互的 Gazebo 面板 |
| 自动跟随或连续验收 | 同一脚本的 `auto` 或 `accept` | 单次动态测试或完整验收，二者分开计分 |
| 实机实用追踪（已验证） | [start_live_track.sh](../scripts/start_live_track.sh) | 启动 60 Hz 纯 RGB 视觉、100 Hz 轻量 CAN 桥接与 50 Hz 柔顺解耦追踪；支持四色板（RTX 3060 CUDA 防误检）与 ArUco 582，`--check` 离线自检、`--dry-run` 干跑、`--show` 可视化 |
| 实机一键回就绪位 | [go_ready.sh](../scripts/go_ready.sh) | 平滑回到就绪位 `[0, 1.0, -0.95, 0, 0.65, 0]`，已使能重连不掉臂 |
| 离线检查影子配置 | [start_shadow.sh](../scripts/start_shadow.sh) `--check` | 读取配置、标定并打印启动命令，不连接设备 |
| 接机后只计算 | `./scripts/start_shadow.sh` | 启动相机、识别、CAN 接收和影子规划，默认 ArUco 582，四色板加 `--profile color` |
| 检查正式配置 | [start_control.sh](../scripts/start_control.sh) `--check` | 调用 [check_runtime.sh](../scripts/check_runtime.sh)，离线检查，不授权运动 |
| 正式控制（严格许可壳） | `start_control.sh` 的控制分支 | 要求视觉已就绪，接管 CAN，可能立即运动。现场步骤见[教程第 4 节](../TUTORIAL.md#robot) |

影子测试前需接好 D435、启动对应 CAN 接口，并关闭重复的相机、识别和接收进程。Ctrl+C 退出影子测试。正式控制由独立进程读取反馈，不能与影子接收器同时占用 CAN。

## 2. 一帧图像如何变成关节目标

```text
# 1. Gazebo 仿真（域 74）
Gazebo 相机 + TF + 仿真关节 → pbvs.py / Servo
    → 目标观测 → 共享跟随算法 → Servo.publish → JointTrajectory → 虚拟机械臂

# 2. 实机实用实时追踪（域 76，start_live_track.sh，已实机验证）
D435 (60 Hz RGB) → pbvs_live_vision (CUDA/OpenVINO/CPU 四色防误检 | ArUco 582) → /pbvs/live/target_pose ─┐
PiPER CAN ↔ pbvs_live_bridge (100 Hz) → /pbvs/live/measured_joints ────────────────────────────────────────┼→ pbvs_live_track (50 Hz 位置优先解耦 / Alignment)
                                                                                                           └→ /pbvs/live/joint_cmd → pbvs_live_bridge → SDK → CAN

# 3. 实机影子与严格许可壳（域 76，pbvs_runtime）
D435 → vision.py → /vision/quality ─┐
真实关节反馈 → StateMonitor ────────┴→ Planner.step → Alignment
    → 共享跟随算法 → Reference（六个关节的候选位置）
        ├─ Shadow  → ShadowBackend → JSONL 记录
        └─ Control → 私有管道 → owner → SafetySupervisor → driver → SDK → CAN
```

正式控制在启动规划前还要通过第 6 节的许可检查。上图展示运行中的数据流。当前目标为夹爪中心在目标板前方非接触悬停，未实现插入或夹爪动作。

## 3. 共享算法和仿真专用逻辑

| 源码 | 负责的计算 |
|---|---|
| [tracking.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/tracking.py) | `observe` 滤波，`rotation_count` 确认大角度变化，`periodic_motion` 和 `fit_motion` 拟合运动，`tracking_twist` 计算末端线速度与角速度，`limit_norm` 限制向量大小 |
| [dynamic.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/dynamic.py) | `local_motion` 估计短时运动，`ReversalPredictor` 根据观测历史判断往返和周期运动，`reversal_deadline` 决定反向补偿时间，`bounded_velocity` 根据雅可比矩阵和关节约束求解六轴速度 |
| [pbvs.py](../piper_ws/pbvs_sim/pbvs.py) | `Servo.cycle` 处理观测，`control` 选择增益，`command_twist` 计算轨迹点，`publish` 直接发送 Gazebo 轨迹。面板和 probe 走专用的 `PanelFilter` |
| [detector.py](../piper_ws/pbvs_sim/detector.py)、[board_pose.py](../piper_ws/pbvs_sim/board_pose.py) | 四色板检测与位姿解算，实机四色视觉也使用这两个模块 |
| [target_motion.py](../piper_ws/pbvs_sim/target_motion.py)、[target_panel.py](../piper_ws/pbvs_sim/target_panel.py) | 分别生成自动轨迹和交互目标。伺服从图像估计运动，不读取目标真值进行预测 |
| [evaluate.py](../piper_ws/pbvs_sim/evaluate.py)、[accept.py](../tests/regression/accept.py) | 分析跟随误差和验收结果 |

**预测与反馈怎样配合？** 设 t 为图像年龄加预测提前量，目标预测位置为 `p + v·t + ½a·t²`。再沿板法向退回悬停距离，得到期望 TCP 位置。位置误差乘以反馈增益，加上限幅后的速度前馈，得到线速度。姿态误差决定角速度。最后根据当前雅可比矩阵求解关节速度。首次突然反向仍可能滞后，预测不能消除全部峰值误差。

## 4. 同一算法为什么会有不同表现

| 项目 | 自动仿真 | 面板仿真 | ArUco 影子配置 |
|---|---|---|---|
| 运动估计 | ReversalPredictor | PanelFilter，含姿态预测 | ReversalPredictor |
| 位置增益 | 11，反向短时 20 | 7 | 7，反向不升至 20 |
| 姿态增益 | 3 | 3 | 3 |
| 末端线速度上限 | 0.18 m/s | 0.18 m/s | 0.06 m/s |
| 末端角速度上限 | 0.75 rad/s | 0.75 rad/s | 0.35 rad/s |
| 入口提前量 / 悬停距离 | 22 ms / 290 mm | 22 ms / 290 mm | 22 ms / 290 mm |
| 如何生成关节位置 | 60 ms 轨迹窗口 | 60 ms 轨迹窗口 | 首周期按 50 Hz，随后按实测周期积分，积分步长最多 50 ms |

实机还对末端加速度单独限幅。若目标沿直线持续以 100 mm/s 移动，影子配置仅允许末端达到 60 mm/s，理想情况下每秒仍会多出至少 40 mm 的跟随距离。**仿真成绩不能直接当作实机精度，影子参数也不代表正式参数。**

自动仿真与实机直接导入同一份共享源码。修改共享函数后需要重新构建运行环境并分别回归。仿真专用的滤波和增益调度不会随之自动进入实机。

## 5. 实机多出来的感知、运动学和规划

| 源码 | 作用 |
|---|---|
| [start_camera.sh](../piper_ws/camera_vision/start_camera.sh)、[observe_vision.sh](../scripts/observe_vision.sh) | 启动 D435 彩色图、对齐深度及视觉节点 |
| [vision.py](../piper_ws/camera_vision/vision.py)、[vision_core.py](../piper_ws/camera_vision/vision_core.py) | 将图像、内参和深度整理成观测，支持四色板与 ArUco 582。ArUco 使用 DICT_ARUCO_ORIGINAL |
| [vision/observation.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/vision/observation.py)、[state_monitor.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/state_monitor.py) | 校验同帧位姿与质量，配对关节反馈并插值到图像曝光时刻，减少运动时的时间错位 |
| [kinematics.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/kinematics.py)、[controller_limits.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/controller_limits.py) | 正运动学、雅可比矩阵、TCP 偏置、固件模型和控制器限位解析 |
| [alignment.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/alignment.py) | `update_visual_observation` 将目标变换到基座系并更新预测，`command` 检查规划余量，`_bounded_command` 限制速度和加速度，生成下一周期关节角 |
| [shadow.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/shadow.py)、[robot_interface.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/robot_interface.py) | 影子和正式控制共用 `Planner.step`，输出带时间戳和单位的 Reference。当前选择 alignment，[pbvs_controller.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/pbvs_controller.py) 为另一条控制分支 |
| [runtime.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/runtime.py) | 分派 preflight、receive、readonly、shadow、control、reset，管理观测与硬件进程通信 |
| [live_vision.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_vision.py) | 60 Hz 纯 RGB 实时视觉前端（规避 D435 对齐深度流瓶颈），支持四色板（自动优先 RTX 3060 CUDA + Top-6 多候选四色 HSV 与黑底中心防误检）和 ArUco 582，提供 `--show` 可视化 |
| [live_track.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_track.py) | 50 Hz 实机控制节点，默认无杠杆解耦 PBVS（消除 PnP 倾角噪声经悬停距离放大导致的平移漂移），支持末端法兰/TCP（`--align tcp --tcp-z`）与相机对准、位置优先有界最小二乘逆解、丢目标平滑减速 `HOLD`，并可选 `smooth` / `dynamic`（`Alignment`） |
| [live_bridge.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/live_bridge.py) | 100 Hz 轻量 CAN 桥接，允许从自然待机位（含 `J2 ≈ -2°`、`J3 ≈ +4°`）退出示教并余弦抬臂至 `READY_POSE`，已使能且处于 `CAN_CTRL` 时跳过 `MotionCtrl_1` 防止重连掉臂，独占 `/tmp/piper-pbvs-owner.lock` 且不碰 `/joint_states` |

坐标变换按以下顺序相乘，右侧先作用。

```text
基座←目标 = (基座←法兰) × (法兰←相机光学系) × (相机光学系←目标)
```

第一项来自曝光时关节角，第二项来自[实机手眼标定](../handeye_ws/calibrations/piper_d435_eih.calib)，第三项来自视觉解算。Gazebo 使用独立的 [sim_mount.calib](../piper_ws/pbvs_sim/sim_mount.calib)。更换实机标定不会改变仿真安装。

影子配置分为 [ArUco](../piper_ws/src/piper_pbvs_ctrl/config/shadow_aruco.yaml) 和 [四色板](../piper_ws/src/piper_pbvs_ctrl/config/shadow.yaml)。当前模型为 S-V1.5-8 对应的 pre_1_6_3，原装夹爪中心沿法兰 Z 偏移 135.8 mm 是模型参考值，待实测。影子记录在 `piper_ws/runtime/shadow-*.jsonl`。SHADOW_PREVIEW 仅供边界诊断，不能据此判定正式控制可用。记录不能直接回放为运动指令。

## 6. 谁决定机械臂能不能动

项目软件许可、PiPER 电机使能和示教模式是三个独立条件。配置检查通过并不会自动使能电机。

| 阶段 | 代码及检查 |
|---|---|
| ① 正式配置 | [safety/permit.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/safety/permit.py) 的 `validate` 核对设备、固件、标定、视觉、控制及运动限制。正式控制只读 `/etc/piper-pbvs/site.yaml`，不接受影子 YAML 覆盖 |
| ② 本机配置 | 只读取 site.yaml，检查目录、归属及权限。启动时自动计算配置摘要，运行中内容变化会中止控制。不再要求独立审批文件或许可期限 |
| ③ 本次确认 | `confirm` 要求非 root 本地交互终端，在 30 秒内输入包含动作、序列号和随机内容的确认短语 |
| ④ 控制权和反馈 | [hardware_backend/owner.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/hardware_backend/owner.py) 独占本机锁，再核对许可和启动反馈，管理 SDK 实例、私有管道、配置一致性及停稳确认 |
| ⑤ 模式切换 | [hardware_backend/mode.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/hardware_backend/mode.py) 正式控制在配置允许且人工确认后自动判断。示教状态请求结束拖动，待机状态请求 CAN MOVE J，每一步等新反馈确认。不会自行使能或恢复急停 |
| 可选回位 | `hardware_backend/initialize.py` 仅在正式控制显式指定 `--initialize` 并人工确认后执行。检查六轴状态，按需使能，确认 CAN 模式和停稳，回到 4800bd8 初姿后再进入跟随。仅通过模拟测试 |
| ⑥ 每条指令 | [safety/supervisor.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/safety/supervisor.py) 检查图像和反馈时效、工作空间、目标突跳、关节限位、跟随误差、单步位移、速度、加速度、加加速度及心跳。对量化关节目标及路径采样点做检查 |
| ⑦ 硬件发送 | [hardware_backend/driver.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/hardware_backend/driver.py) 的 `submit` 在监督通过后调用 SDK 的 MotionCtrl_2 和 JointCtrl。停止时总线可用才可请求 EmergencyStop |
| ⑧ 停止锁存 | owner 在正式会话启动时创建 `/var/lib/piper-pbvs/stop.lock`。正常退出或异常中断后仍保留。再次启动前按[复位流程](safety.md)确认停稳，reset 本身也会连接 SDK |

软件检查不能保证连续避碰、实际制动距离或断线后的停止能力。独立急停、现场隔离和总线独占仍需现场确认。本机锁和 ROS 域隔离不提供发布者身份认证。

## 7. 当前进度与待验证项目

- **仿真**：本地 Git 标签 `sim-20261226-accept-30of30` 对应连续验收 30/30；动态 auto 平均位置误差 1.823 mm，最大 8.832 mm。
- **离线回归**：控制包 137 项 `pytest`（含 `test_live_track.py`）、仿真单元与 `tests/regression/shadow_ros.py`、`tests/regression/live_track_ros.py`（域 98 隔离闭环）全部通过。
- **实机实用追踪（2026-12-29 已验证）**：已通过 [start_live_track.sh](../scripts/start_live_track.sh) 完成 ArUco 582 与四色板双目标的实机静态与手持动态非接触追踪（裸法兰 `--align tcp --tcp-z 0.0`）。四色板在 RTX 3060 CUDA 下稳定 59.5–59.9 Hz、零误检，丢目标平滑原地保持并在重现后恢复跟随。
- **待完成（任务书正式实机验收项）**：
  1. 实机手眼标定复标（当前沿用 26 组历史样本，一致性 RMS 15.57 mm / 2.38°，需精标以支撑物理 <5 mm 对准）及销钉/夹爪安装后的真实 `tcp_z` 标定；
  2. 实机静态 ±15° 初始偏差收敛时间（≤3 s）与物理稳态误差（<5 mm、<5°）定量测量；
  3. 实机连续 30 次对准实验统计（成功率 ≥95%）与 0.1 m/s 定速运动平台跟随及 1–2 s 遮挡重捕获实测；
  4. 如需使用严格许可壳（`pbvs_runtime control`），还需补齐 `/etc/piper-pbvs/site.yaml` 空值并完成现场复核。

## 数据契约

| 数据 | 类型 | 用途 |
|---|---|---|
| 域 74 /joint_states | sensor_msgs/msg/JointState | 仅仿真实测 |
| /arm_controller/joint_trajectory | trajectory_msgs/msg/JointTrajectory | Gazebo 单点，前瞻 60 ms |
| /pbvs/camera/image_raw、camera_info | sensor_msgs/msg/Image、CameraInfo | 仿真相机 |
| /pbvs/target_pose_base | geometry_msgs/msg/PoseStamped | 优化仿真为板位姿；旧轻量节点为期望工具。禁止跨模式桥接 |
| /pbvs/plant/measured、/pbvs/plant/reference | sensor_msgs/msg/JointState | 独立轻量数值仿真反馈和指令 |
| /pbvs/measured/joints | sensor_msgs/msg/JointState | 只读接收器，joint1 至 joint6，rad，三组反馈最早时间 |
| /vision/quality | std_msgs/msg/String | 同帧 JSON，capture stamp、frame_id、XYZ 米、xyzw、深度和校验信息 |
| /vision/target_pose_camera、/vision/target_valid | geometry_msgs/msg/PoseStamped、std_msgs/msg/Bool | 观察用，控制不拆开匹配这两个话题 |
| /pbvs/runtime/status | std_msgs/msg/String | WAITING 原因、状态、实测关节、图像年龄；计算时含目标和 FK TCP |
| /pbvs/live/measured_joints、/pbvs/live/joint_cmd | sensor_msgs/msg/JointState | 实用追踪栈专用实测关节反馈（100 Hz）与目标关节指令（50 Hz），严禁与 `/joint_states` 混用 |
| /pbvs/live/target_pose、/pbvs/live/status | geometry_msgs/msg/PoseStamped、std_msgs/msg/String | 实用追踪栈 60 Hz 相机系目标位姿与视觉/控制运行状态 JSON |
| 私有 Reference | Python 不可变数据对象 | 单调时间戳、六轴 rad、显式百分比、参考周期、关节名、单位。禁止直接桥接为 ROS 命令 |
| 安全许可 | 独立进程内部状态 | 审核配置、挑战确认、持锁、反馈和健康检查共同决定，不订阅使能话题 |

ROS 观测以系统时间秒为基准，控制命令与看门狗用同机单调秒。硬件模式拒绝仿真时钟，监测两时基偏移。控制目标是期望 TCP，不把相机点直接当成基座点。
