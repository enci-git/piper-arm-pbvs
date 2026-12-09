# PiPER + RealSense D435 实物眼在手标定与 PBVS 闭环控制工作记录

- **日期**：2026-12-07 ~ 2026-12-09
- **课题**：基于位置视觉伺服（PBVS）的机械臂销孔对准控制算法设计与实现
- **硬件平台**：AgileX PiPER 6-DOF 机械臂（candleLight USB-to-CAN，`1 Mbps`）+ Intel RealSense D435（眼在手 Eye-in-Hand）
- **软件环境**：Ubuntu 22.04.5 LTS / ROS 2 Humble / Python 3.10 / `piper_sdk 0.6.2` / `easy_handeye2` / `aruco_opencv`

---

## 一、阶段性完成工作

### 1. PBVS 控制算法包开发与仿真基准验证（`piper_ws/src/piper_pbvs_ctrl`）
- **`kinematics.py`**：基于 `piper_description.urdf`（固件 `≥ S-V1.6-3`）实现精确 6-DOF 正运动学（FK）、解析几何雅可比矩阵、自适应阻尼最小二乘（DLS）逆速度求解、软关节限位保护与关节速度限幅。实机交叉校验显示 FK 与固件 `/end_pose_stamped` 姿态误差仅 **`0.26°`**。
- **`pbvs_controller.py`**：实现分段自适应笛卡尔 PBVS 控制律、低通滤波目标速度前馈、速度/加速度斜率限幅、近距平滑死区（`2 mm / 0.8°` 防微震），以及目标丢失稳停保护状态机。
- **`handeye_loader.py`**：统一兼容师兄 `handeye_calibrate.py` 输出的 `calibration_candidates.json` 以及 `easy_handeye2` 输出的 `.calib` 文件（自动右乘 D435 `camera_link -> camera_color_optical_frame` 静态外参）。
- **`aruco_target_node.py`**：实时检测 `DICT_ARUCO_ORIGINAL`（`ID 582`，黑框实测 `50 mm`），使用 `SOLVEPNP_IPPE_SQUARE` 求解 6D 位姿并做 EMA + 四元数低通滤波，输出 `/hole_pose_in_camera` 与带画面正中黄色十字准星的 `/aruco/debug_image`。
- **`pbvs_node.py` & 启动文件**：实现 `50 Hz` 闭环控制节点与多场景 launch：
  - `pbvs_sim.launch.py`：轻量离线闭环仿真；
  - `pbvs_aruco_real.launch.py`：实机 ArUco `ID 582` 6-DOF 跟踪联调（支持 `align_camera_center` 视野居中模式与末端尖端对准模式切换）；
  - `pbvs_team_real.launch.py`：直接对接队友实物视觉 `/vision/target_pose_camera` 与 `piper_d435_eih.calib`。

#### 离线闭环仿真基准测试结果（`scripts/run_benchmark.py`）
| 考核指标 | 任务书要求 | 实测结果 | 状态 |
|---|---|---|---|
| 静态对准误差 | < 5 mm，角度 < 5° | 均值 **2.21 mm / 0.63°**；ROS 2 实测 **1.462 mm / 0.283°** | 达标 |
| ±15° 收敛时间 | ≤ 3 s，无持续超调 | 均值 **1.36 s**，最大 **1.83 s** | 达标 |
| 0.1 m/s 动态跟随 & 丢失重捕获 | 稳定跟随，丢失 ≤ 2 s 重捕获 | 跟随末段 **4.05 mm / 0.04°**；重捕获 **1.80 s** | 达标 |
| 连续 30 次对准成功率 | ≥ 95% | **29/30（96.7%）** | 达标 |
| 闭环刷新频率 & 安全限位 | ≥ 10 Hz，无关节超限 | 实测 **29.7 ~ 50.0 Hz**（单步 `0.52 ms`），**0 次超限** | 达标 |

---

### 2. 实体 Ubuntu 主机（`fec@10.15.243.30`）眼在手标定
- 使用 `handeye_ws`（`easy_handeye2` + `aruco_opencv` + `start_robot_feedback.sh`）采集 **26 组**多轴姿态样本，生成标定文件并备份至 `handeye_ws/calibrations/piper_d435_eih.calib`：
  - **`link6 -> camera_link`**：平移 `[-58.9, +16.2, +62.7] mm`，旋转四元数 `[0.0139, -0.7155, 0.0274, 0.6980]`（约绕 Y 轴 `-91.4°`）。
  - **换算至光学坐标系 `link6 -> camera_color_optical_frame`**：平移 `[-60.81, +31.07, +62.43] mm`，`rpy = [1.40°, -1.34°, -87.36°]`。
  - **26 组样本离线精度评估**：旋转 RMS = **`2.38°`**（均值 `2.14°`），位置 RMS = `15.57 mm`（验证 `50 mm` 码尺寸无误）。
- 实机定位复核：成功通过 `base_link -> link6 -> camera_link -> camera_color_optical_frame -> marker_582` 读取到目标在基座系下 3D 坐标。

---

### 3. 实机 PBVS 6-DOF 跟随联调
- 打通 `can0 -> piper_single_ctrl -> /joint_states -> pbvs_node -> /hole_pose_in_camera -> D435` 实机全链路。
- 相机流优化至 **`960×540@30fps`**（USB 3.2 直连，关闭深度流与自动曝光降频），`/hole_pose_in_camera` 实测满帧 **`29.92 Hz`**（标准差 `7.4 ms`）。
- PBVS 控制闭环实测稳定 **`50.0 Hz`**，完成平滑抬臂至居中准备姿态与 `ID 582` 实时 6-DOF 平移 + 旋转跟随。

---

## 二、遇到的问题、根因分析与解决方案汇总

| 编号 | 现象 | 根本原因 | 解决方案与经验总结 |
|---|---|---|---|
| 1 | `rqt_calibrator.py` 启动即崩溃退出 | `rqt` 插件缓存未刷新，找不到 `RqtHandeyeCalibrator` | 启动时加 `--force-discover` 参数刷新插件缓存 |
| 2 | `aruco_tracker` 在 `1280×720` 下 `/aruco_tracker/debug` 纯黑无帧 | `1280×720` RGB 单帧约 `2.7 MB`，`aruco_opencv` 默认 `BEST_EFFORT` UDP 订阅在 FastDDS 下发生分片丢包 | 图像订阅 QoS 改为 **`RELIABLE`**（`-p image_sub_qos.reliability:=1`），`aruco_target_node` 亦改为 `RELIABLE` 订阅 |
| 3 | `pbvs_node` 持续发指令但机械臂完全不动（原因一） | `piper` 官方 `start_single_piper.launch.py` 将输入话题重映射到 `/joint_states`，与默认 `/joint_ctrl_single` 不一致 | 实机 launch 显式设置 `joint_cmd_topic: '/joint_states'` |
| 4 | 机械臂使能成功但关节纹丝不动（原因二） | 机械臂固件处于 **`TEACHING_MODE (ctrl_mode=2)`**，直接发 `MotionCtrl_2` 无效 | 必须先发 **`MotionCtrl_1(0x02, 0x00, 0x02)`** 退回 `STANDBY(0x0)`，再 `EnablePiper()` + `MotionCtrl_2(0x01, 0x01, vel, 0)` 切入 `CAN_CTRL(0x1)` |
| 5 | 高频控制几秒后 `can0 is loss` 掉线，且 D435 帧率跌至 `1.4 fps` | Dell G15 笔记本上 D435 高带宽（720p+深度）与 `gs_usb` CAN 存在 xHCI 带宽冲突；同时 D435 默认开启 `auto_exposure_priority` 在室内暗光自动降频 | 1) `can0` 设置 `restart-ms 100` 与 `txqueuelen 1000`；<br>2) 单目跟踪阶段关闭深度流，使用 `960×540@30fps` 或 `640×480@30fps`；<br>3) 关闭 `rgb_camera.auto_exposure_priority=false`；帧率从 `1.4 fps` 提升至 **`29.92 fps`** |
| 6 | 机械臂在全折叠零位起步不动或目标丢失后退死在限位墙 | 1) 折叠零位 `joint2≈0, joint3≈0` 紧贴软限位与奇异区；<br>2) 悬停距离设 `28 cm` 过远 + 丢目标自动后退（`reacquire_retreat_vel=0.03`）把机械臂退死在 `joint2=0.05, joint3=-0.06` | 1) 启动前先平滑插值抬臂到居中工作姿态 `[0.0, 1.0, -0.95, 0.0, 0.65, 0.0]`；<br>2) 将 `reacquire_retreat_vel` 改为 `0.0`（丢目标原地稳停）；<br>3) 悬停距离调整为 `16 cm` |
| 7 | 末端夹爪对正二维码时，二维码偏在画面边缘容易出画 | D435 镜头相对 `link6` 法兰中心有 **`6.8 cm` 横向偏心**，近距离下投影偏移 ~180 px，接近画面短边极限 | 新增 `align_camera_center` 参数：中远距跟踪时置 `true` 将目标锁死在画面正中十字准星，近距精插孔阶段再切回 `false` 对准夹爪/销钉尖端 |
| 8 | 多次重启后后台残留多个 `piper_single_ctrl` 进程争抢 `can0` | `piper_single_ctrl` 与 `realsense2_camera_node` 阻塞在 CAN/USB I/O 忽略普通 `SIGTERM` | 停止这两个进程时使用 `pkill -9` 并用 `ps aux` 复核 |
| 9 | 标定位置 RMS 偏高（`15.57 mm`） | 单 ArUco 4 角点 PnP 噪声 + 几帧采样外点 + `start_robot_feedback.sh` 默认引用 `piper_description_old.urdf`（与新固件 `j2/j3` 差 `2°`） | 待后续优化：换新 URDF、开启 `aruco_tracker` 亚像素角点细化并用棋盘格/剔除外点重标 |

---

## 三、下一步待办计划

1. **提升手眼标定位置精度（目标 RMS < 3 mm）**：将 `start_robot_feedback.sh` 换为新固件匹配的 `piper_description.urdf`，开启亚像素角点细化并重新固定标定板采集。
2. **接入队友实物销孔视觉 `/vision/target_pose_camera`**：使用 `pbvs_team_real.launch.py` 完成真机四色销孔板 PBVS 闭环对准。
3. **两段式对准与 TCP 标定**：完成销钉末端 TCP 精确标定，实现“中远距 `align_camera_center=true` 稳锁视野 -> 近距 `align_camera_center=false` 末端毫米级销孔对准”。
4. **实机考核数据采集与论文绘图**：利用 `/pbvs/status`（JSON 格式）录制 30 次静态对准、±15° 阶跃响应及 `0.1 m/s` 动态跟随曲线，对照毕设任务书 5 项指标整理实验数据。
