# 架构和数据流

```text
Gazebo/74                                      硬件域/76
相机、TF、关节反馈                              D435 → vision.py → /vision/quality
   ↓                                              ↓
tracking + 可选 PanelFilter                            Observation + StateMonitor ← 三组实测关节
   ↓                                              ↓
SimulationServo                              Planner → Alignment → tracking
   ↓                                              ↓
Reference ──────────────────────────────── Reference + 图像时间与目标
   ↓                                              ├→ ShadowBackend → JSONL
GazeboBackend → JointTrajectory                   └→ 私有进程管道
                                                    ↓
                                      独立 CAN owner 中的 SafetySupervisor
                                                    ↓
                                      PiperHardwareBackend → SDK MOVE J
                                                    ↓
                                      反馈、命令期限、停稳检查
```

独立硬件急停和现场保护不依赖上图的软件。控制模式的 owner 同时采集反馈，向父进程返回关节快照，不需要另启 receive。只读与影子只从 receive 或合成数据取得关节信息。控制进程不订阅 ROS 关节命令。ROS 域隔离和本机锁不提供对抗恶意发布者的认证，部署还需总线排他和通信访问控制。

## 代码索引

以 piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl 为包根。robot_interface.py 定义 Reference 及 submit/stop；gazebo_backend/backend.py 仅在提交时加载轨迹消息。shadow.py 负责非驱动计算和只写记录。state_monitor.py 将反馈配对、检查时间并在图像采集时刻插值。vision/observation.py 将同一帧的质量和位姿共同验收。runtime.py 组织只读、影子和控制。safety/permit.py、supervisor.py 分别负责许可和逐周期约束。hardware_backend/owner.py、driver.py 负责独立监督进程和唯一 SDK 实例。

Gazebo 与实机规划共用 tracking.py，仿真和实机 alignment 都由同一份手眼标定换算彩色光学系，时间基准和执行限幅各自独立。Gazebo 中的 D435 外壳和支架居中安装，传感器使用独立的标定光心。

面板根据悬停目标的逆解限制虚拟板运动。只有 panel 和 probe 使用 PanelFilter 从相机观测估计角速度并补偿滞后。目标指令和 Gazebo 真值不进入伺服计算。实机配置显式选择 alignment，旧模式保留用于数值对照。详见[迁移记录](alignment.md)。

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
| 私有 Reference | Python 不可变数据对象 | 单调时间戳、六轴 rad、显式百分比、参考周期、关节名、单位。禁止直接桥接为 ROS 命令 |
| 安全许可 | 独立进程内部状态 | 审核配置、挑战确认、持锁、反馈和健康检查共同决定，不订阅使能话题 |

ROS 观测以系统时间秒为基准，控制命令与看门狗用同机单调秒。硬件模式拒绝仿真时钟，监测两时基偏移。控制目标是期望 TCP，不把相机点直接当成基座点。
