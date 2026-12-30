# PiPER 视觉伺服操作教程

适用于本机 Ubuntu 22.04、ROS 2 Humble、Python 3.10 和当前四色板、ArUco 582 运行版。以下每个独立操作默认从项目根目录开始。

[系统架构与源码索引](docs/architecture.md) 介绍了 Gazebo 仿真与实机实用追踪两套运行主线的关系与数据流。

| 目的 | 从这里开始 | 是否连接设备 |
|---|---|---|
| 新机安装、编译、查看入口 | [1 环境](#setup) | 否 |
| 算法测试、轻量 ROS、视觉测试 | [2 离线验证](#offline) | 否 |
| 交互面板、动态跟随、连续 30 次、复算 | [3 Gazebo](#gazebo) | 否 |
| 四色板 / ArUco 实机动态追踪与一键回就绪位 | [4 实机](#robot) | 按步骤连接 |
| 拍照、录包、回放、遮挡实验 | [5 数据](#data) | 采集需要相机 |
| 旧手眼、ArUco、棋盘格、TF、离线求解 | [6 标定](#calib) | 按步骤连接 |
| 数据集、训练、ONNX 导出 | [7 模型](#model) | 否 |
| 故障定位、结果位置 | [8 排查](#debug) | 取决于当前模式 |

首次在已有环境体验仿真，只需在图形桌面的新终端运行以下两行。缺少运行版安装目录时先完成第 1 节。

```bash
cd /home/fec/piper-vision-servo
./scripts/simulation.sh panel
```

每个终端只加载一种环境。域 74 给 Gazebo，75 给轻量模型，76 给实机，81 给回放，98 给合成测试。不要将这些域的关节话题互相桥接。旧域 0 的驱动、旧实机 launch 和历史使能命令已退出当前流程。

<a id="setup"></a>
## 1 环境与构建

使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10。以下按本机绝对路径书写。若尚无 ROS，先按 [ROS 2 Humble Ubuntu 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置软件源与桌面环境。确认 /opt/ros/humble/setup.bash 存在。

### 新机准备

先检查 scripts/install_dependencies.sh、scripts/setup_python.sh 与 requirements/runtime.txt。以下安装会写入系统和用户环境，只限新机或已批准的环境维护，已有环境可跳过安装。

```bash
cd /home/fec/piper-vision-servo
bash scripts/install_dependencies.sh all
sudo apt-get install g++ pkg-config libfcl-dev libassimp-dev python3-pytest python3-yaml x11-utils util-linux iproute2
bash scripts/setup_python.sh
```

安装脚本使用 Ubuntu 与 ROS 软件源，提供 Gazebo Classic、RealSense、cv_bridge、Qt、ROS 工具与 CAN 库。若可选 ArUco 包在镜像源不可用，先按脚本分开核对仿真及相机依赖。Python 脚本创建 pbvs_sim/.venv 并安装 CPU ONNX Runtime，系统用户环境安装 piper_sdk==0.6.2。训练依赖 requirements/training.txt 单独管理。已有 GPU 环境不要重复运行安装脚本。CUDA 推理还依赖 pbvs_sim/runtime/ort-gpu 内的匹配 ONNX Runtime、cuDNN、CUDA 库和主机 NVIDIA 驱动；这些忽略文件在本机快照中，普通 Git 克隆不含它们。

### 可选 GPU 推理环境

本机已有 runtime/ort-gpu 时跳过。下列命令仅用于缺少该目录、且有兼容 NVIDIA 驱动的新机器。版本对应本机原安装缓存。日常运行不依赖下载的 wheel 文件。

```bash
(
  cd piper_ws/pbvs_sim || exit 1
  test ! -e runtime/ort-gpu || exit 1
  .venv/bin/python -m pip install --no-deps --target runtime/ort-gpu \
    onnxruntime-gpu==1.20.2 nvidia-cuda-runtime-cu12==12.4.127 \
    nvidia-cuda-nvrtc-cu12==12.4.127 nvidia-cublas-cu12==12.4.5.8 \
    nvidia-cudnn-cu12==9.1.0.70 nvidia-cufft-cu12==11.2.1.3 nvidia-curand-cu12==10.3.5.147
)
```

### 本机编译与检查

```bash
cd /home/fec/piper-vision-servo
./scripts/build_runtime.sh
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
ros2 pkg executables piper_pbvs_ctrl
(cd piper_ws/src/piper_pbvs_ctrl && python3 -m pytest -q -p no:cacheprovider test)
piper_ws/pbvs_sim/.venv/bin/python tests/regression/vision_smoke.py
```

运行版只构建 description、gazebo、msgs 和 pbvs_ctrl，不安装旧 Piper 执行节点。运行前缀是 piper_ws/runtime/install。使用新终端，不叠加旧 piper_ws/install。构建还把 board_pose.py、detector.py 与 best.onnx 按字节导出到 runtime/vision，已存在但不同就拒绝覆盖。视觉冒烟测试使用仓库中的 tests/fixtures/board.png。

全包开发检查可从项目根目录执行以下命令。此过程不调用设备。

```bash
source /opt/ros/humble/setup.bash
(cd piper_ws && colcon --log-base runtime/all_logs build --base-paths src --build-base runtime/all_build --install-base runtime/all_install)
source piper_ws/runtime/all_install/setup.bash
(cd handeye_ws && colcon --log-base runtime/verify_logs build --base-paths src --build-base runtime/verify_build --install-base runtime/verify_install)
```

legacy scripts/build.sh 会尝试 rosdep 安装和写旧前缀，日常使用 build_runtime.sh。不要在备份目录内编译。

<a id="offline"></a>
## 2 离线验证与轻量仿真

在根目录运行。第一项是旧控制器的数值对照，第二项覆盖对准算法与实时追踪单元测试，第三项在隔离域 98 校验 `live_track` 的 ROS 2 闭环流程（也可以直接运行 `./scripts/check_algorithm.sh` 一键执行）。

```bash
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
(cd piper_ws/src/piper_pbvs_ctrl && PYTHONPATH=. python3 -B scripts/run_benchmark.py)
(cd piper_ws/src/piper_pbvs_ctrl && OPENBLAS_NUM_THREADS=1 python3 -m pytest -q test)
ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 python3 -B tests/regression/live_track_ros.py
```

轻量模型使用旧数值控制器，适合检查 ROS 消息链。两个终端都先执行以下公共命令。

```bash
cd /home/fec/piper-vision-servo
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
export ROS_DOMAIN_ID=75 ROS_LOCALHOST_ONLY=1
```

终端 1 启动，终端 2 查询。用 Ctrl+C 分别退出。

```bash
# 终端 1
ros2 launch piper_pbvs_ctrl pbvs_sim.launch.py
```

```bash
# 终端 2
ros2 topic echo /pbvs/status --once
ros2 topic hz /pbvs/status
```

<a id="gazebo"></a>
## 3 Gazebo 三维仿真

先按[安装说明](#setup)构建。保持显示会话可用，在工程根目录运行。四种模式每次选一个，互斥使用域 74、localhost 和 Gazebo 端口 11375。

```bash
cd /home/fec/piper-vision-servo
./scripts/simulation.sh panel
```

平移速度 5–100 mm/s，默认 35。角速度滑块 1–20 °/s，默认 10，限制的是旋转角参数的变化率。可同时按平移键和旋转键，松开后目标保持当前位置和姿态。

| 操作 | 范围与行为 |
|---|---|
| 左右、上下、Q/E | 以初始相机画面为基准，横向、竖向、深度输入上限分别为 ±400、±300、±350 mm，Q 拉近，E 推远 |
| W/S、A/D、Z/X | 绕初始盘面 X、Y、Z 旋转，输入上限 ±45°、±60°、±160°，采用 Rz Ry Rx 顺序 |
| 六轴滑块 | 滑动设定目标，按当前速度逐步移动。数字显示已请求的位置，触到逆解边界时回退到上一个可达点 |
| 水平往返、圆形 | 横向 ±265 mm、半径 105 mm |
| 旋转、复合 | 盘面往复 ±95°、三轴平移叠加三轴旋转 |
| 八字、螺旋、随机 | 八字横向 ±205 mm，螺旋深度 0–170 mm，随机路径使用固定种子便于复测 |
| R、空格 | R 将位置和姿态一起回中，空格停止虚拟目标 |

从中心出发，单轴测试端点为横向 −270/+280 mm、竖向 −120/+115 mm、深度 −170/+295 mm，X、Y、Z 旋转分别为 −9/+8°、−19/+19°、−100/+125°。这些端点不能任意组合。运行 `./scripts/simulation.sh scan` 离线扫描各轴逆解边界，`./scripts/simulation.sh range` 在 Gazebo 中驱动面板逐轴往返，再测试组合路径，统计结果在对应 RUN 的 `piper_ws/pbvs_sim/results/metrics.txt`。

面板根据 290 mm 悬停目标逐步求逆解，对关节限位保留 0.08 rad 余量，避开腕部第五轴零位附近，目标中心和 TCP 高度须至少 120 mm。面板接近肘部折叠时自动减速，目标逆解要求 J3 ≥ −2.56 rad，仿真伺服对 J3 另设 −2.76 rad 下界。组合姿态可能提前触发“已到边界”，可反向移动或回中。此检查不保证全程无碰撞或始终可见。失去视觉时自动停住目标，仍可尝试 R 回中。面板模式仅使用视觉观测估计角速度，真值用于显示与评分。绿色区域对应位置误差小于 5 mm。

点击“打开三维视图”启动 gzclient。关闭面板或在启动终端按 Ctrl+C 后等待 STOP_OK。该入口仅结束本次子进程，超时保留会话号供检查，不做全局杀进程。空格只停目标。需要单独查看腕部图像时另开终端。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/fec/piper-vision-servo/piper_ws/pbvs_sim/panel_transport.xml
ros2 run rqt_image_view rqt_image_view
```

选择 /pbvs/camera/image_raw。结束时自行关闭单独启动的查看器。运行下一轮前退出该域其他节点。

### 自动验收

```bash
./scripts/simulation.sh auto
./scripts/simulation.sh probe
PBVS_TRANSPORT=default ./scripts/simulation.sh auto
```

用 `./scripts/simulation.sh constant` 补测沿世界 Y 轴的 0.1 m/s 匀速往返（相对轨迹中心 ±100 mm，10 秒，5 次反向，遮挡 1 秒），结果保存在该 RUN 的 results/metrics.txt。auto 是 0.1 m/s 峰值正弦、遮挡和重现，probe 是离屏面板的静止、35 mm/s 水平、回中、圆形、旋转、复合、手动 Z 轴负转 90° 和停止。第三条保留原自动传输对照。每次新目录由 RUN= 输出，进入其 piper_ws/pbvs_sim 查看 sim.log、results/metrics.txt、CSV 与预览。probe 记录 Qt 图像更新及 TCP 位置和姿态误差，未测屏幕合成。

无 GPU 库时用以下 CPU 推理入口，仍需有效桌面，渲染由系统选择。

```bash
PBVS_RENDERER=system PBVS_BACKEND=cpu ./scripts/simulation.sh panel
```

默认域隔离检查要求无其他节点。不要在实物网络启动 Gazebo，不用旧 stop_sim.sh 结束新入口。原 pbvs_sim 下脚本、面板及模型保留用于回放，不会自动获得新启动器的传输和退出改进。

### 任务书仿真回归

```bash
cd /home/fec/piper-vision-servo
./scripts/simulation.sh accept
```

从根目录运行 `./scripts/simulation.sh accept`。除原有 Gazebo 环境外，网格检查使用 g++、pkg-config、libfcl-dev、libassimp-dev。保留 RUN 对应目录，原始记录在其中的 piper_ws/pbvs_sim/results 下。在该场景目录可用 `python3 /home/fec/piper-vision-servo/tests/regression/accept.py results/accept` 离线复算。非零退出表示未通过或记录不全。旧 auto 的 2.5 秒长遮挡仍保留。新启动器默认使用 alignment 初姿，旧 tracking 仍在 scene.py。

- 每次连续改变目标板位姿，保持 4 秒，三个板局部轴各 10 次。板相对中心姿态交替 ±7.5°，同轴相邻目标相差 15°，首次及换轴时偏差较小。叠加平移扰动。记录实际初始角度，未穷举全部组合。
- 用 Gazebo 目标真值和实测关节正解计分。理想 TCP 在板前方 290 mm，属于非接触悬停对准。真值只用于评分。取最后一次误差越界或停发之后持续合格至该步结束的起点，限 3 秒。静态位置和角度严格小于 5 mm、5°。末秒 TCP 三轴极差向量的模小于 5 mm 作为附加抖动筛查。每步指令频率至少 10 Hz。至少 29 次通过。
- 随后沿世界 Y 轴以 40 mm 振幅、0.1 m/s 峰值正弦运动 10 秒。附加跟随判据为零延时相关系数至少 0.95、指令间隔至多 150 ms。另安排 1 秒遮挡，从隐藏阶段开始到识别和恢复跟踪均限 2 秒。收敛和重捕获使用仿真时间，频率使用墙钟时间。
- 从伺服日志开始检查六轴位置限位。按控制采样检查非相邻连杆、夹爪、地面和板，包围盒不能确认分离时用 FCL 检查连杆 STL。手指使用全行程包围盒，不判定两指间接触。固定底座与地面、相邻安装面、仅有视觉模型的相机和支架和未建模销钉不在范围内。采样间隔内的碰撞与启动复位阶段未验证。不得外推至实物。

### 本机回归结果

2026-12-16 的两次测试分别验证自动验收和交互面板。两者均使用居中的 D435 外壳和标定光学系。

- [自动验收](docs/regression/accept-20261216.txt)（accept.4fCcw6Wr）通过 30/30。末秒最大误差 3.194 mm、0.646°，最长收敛 2.274 s。动态平均 1.966 mm、最大 13.749 mm，遮挡开始后 1.034 s 恢复指令。此轮在新增面板专用角速度预测前完成。
- [面板回归](docs/regression/probe-20261216.txt)（probe.qffVfNQc）使用 35 mm/s 和 10 °/s。60° 旋转、复合、手动 −90° 的平均姿态误差依次为 0.705°、1.333°、0.985°。复合位置误差均值 4.002 mm，峰值 7.107 mm，76.523% 的采样小于 5 mm。err 数组依次为均值、均方根、中位数、95 分位、最大值和小于 5 mm 的百分比。该测试未遍历整个工作空间。

#### 历史结果

[2026-12-15 逐次数据](docs/regression/accept-20261215.txt) 来自 accept.nsCCrMB4。首轮 accept.10KtaVCc 使用 tracking 初姿，第 3、5 关节触限后丢失目标，未通过。改用 alignment 初姿后，场景随起始姿态重新生成，目标板中心随之改变。新旧动态误差不可作为单独某个算法改动的对照。

第二轮 30 步均在 3 秒内持续进入误差阈值，平均 1.278 秒，最长 2.190 秒。末秒最大位置误差 3.002 mm，最大角误差 0.565°。第 4 步附加运动范围 5.209 mm 超出筛查值，合计 29/30。动态 498 个控制点，平均 1.878 mm，最大 16.687 mm。从隐藏开始到识别 1.032 秒，到恢复指令 1.100 秒。7258 个控制样本最小关节位置余量 0.204 rad，检查范围内未检出相交。原始 summary.txt 将间隔 120 秒的两段 initial 合并，故该行频率无效。已将首段改名 warmup，逐次数据由独立计分脚本生成，不受影响。

### 结果复算和离线自检

使用实际 RUN 路径。以下示例引用本机保留的 12 月 16 日验收场景。accept.py 针对完整 30 步数据，auto 模式只运行 stats.py 和 ages.py，并把前缀换成 results/auto。重算不需要启动 Gazebo。

```bash
root=/home/fec/piper-vision-servo
run="$root/piper_ws/runtime/accept.4fCcw6Wr"
(
  cd "$run/piper_ws/pbvs_sim" || exit 1
  python3 "$root/tests/regression/accept.py" results/accept
  python3 "$root/tests/regression/stats.py" auto results/accept
  python3 "$root/tests/regression/ages.py" results/accept
)
```

仿真使用固定的 `piper_ws/pbvs_sim/sim_mount.calib`，与 c8bab80 的仿真相机安装一致。重新标定实机不会移动仿真相机。共享视觉回归见 [12 月 18 日验收](docs/regression/accept-20261218.txt)。与 [12 月 16 日](docs/regression/accept-20261216.txt) 相比，两次均通过 30/30，动态均值 1.966 → 1.955 mm，P95 为 4.518 → 4.926 mm，静态末秒最大误差 3.194 → 3.933 mm。单次结果有波动。此数据只对应 Gazebo。

面板逻辑和伺服单元测试在新终端运行。测试从 runtime 安装目录读取机器人描述，无需预先启动 Gazebo。若开启面板后需要取单帧，在另一个加载域 74 的终端进入同目录执行 `python3 capture.py`，会写入 gazebo-frame.png。

```bash
cd /home/fec/piper-vision-servo/piper_ws/pbvs_sim
source /opt/ros/humble/setup.bash
source ../runtime/install/setup.bash
python3 -B -m unittest check_panel check_scene
.venv/bin/python -B check_servo.py
```

<a id="robot"></a>
## 4 实机操作

实机统一通过 [start_live_track.sh](scripts/start_live_track.sh) 和 [go_ready.sh](scripts/go_ready.sh) 运行（ROS 域 76，`ROS_LOCALHOST_ONLY=1`）。当前为非接触悬停对准，未实现插入或夹爪动作；上电前请确保机械臂周围净空、急停开关触手可及，且无其他 CAN 主站进程同时运行。

### 4.1 离线自检与连接前准备

1. 确认 D435 已接 USB 3.0 接口、PiPER 已通电且 SocketCAN 接口已开启（例如 `ip -details link show type can` 确认 `can0` 为 UP）。
2. 先执行离线自检（不连接相机或 CAN）：

```bash
cd /home/fec/piper-vision-servo
./scripts/start_live_track.sh --check --target color
./scripts/start_live_track.sh --check --target aruco
```

### 4.2 一键实机动态追踪（已实机验证）

该入口串联三个轻量节点：
- `pbvs_live_vision`：60 Hz 纯 RGB 视觉（四色板自动优先 RTX 3060 CUDA + Top-6 多候选四色 HSV 与黑底中心防误检；ArUco 582 亚像素检测）；
- `pbvs_live_track`：50 Hz 位置优先无杠杆解耦控制，丢目标自动平滑减速原地 `HOLD`，目标重现后自动恢复跟随；
- `pbvs_live_bridge`：100 Hz 轻量 CAN 桥接，允许从自然待机位（含 `J2 ≈ -2°`、`J3 ≈ +4°`）退出示教、确认 6 轴使能与 `CAN_CTRL` 后余弦抬臂至就绪位，已使能重连不掉臂，带关节软限位、单步跳变、超前量与工作空间护栏，且使用专用话题 `/pbvs/live/measured_joints` 与 `/pbvs/live/joint_cmd`（不发布到 `/joint_states`）。

```bash
# 1. 现场干跑（仅使能抬臂 + 视觉识别，不下发追踪指令）
./scripts/start_live_track.sh --target aruco --speed-profile slow --dry-run

# 2. 四色板实机动态追踪（推荐：末端法兰对准、400 mm 黄金悬停距离、带实时标注窗口）
./scripts/start_live_track.sh --target color --speed-profile dynamic --align tcp --tcp-z 0.0 --standoff 0.40 --show

# 3. 二维码 ArUco 582 实机动态追踪（裸法兰 380 mm 悬停，兼顾底部视野与稳定性，带实时标注窗口）
./scripts/start_live_track.sh --target aruco --speed-profile dynamic --align tcp --tcp-z 0.0 --standoff 0.38 --show

# 4. 单独平稳回居中就绪位 [0, 57.3°, -54.4°, 0, 37.2°, 0]
./scripts/go_ready.sh
```

常用参数：`--tcp-z 0.1358`（安装夹爪/销钉后按实测法兰到销尖长度填写）、`--align camera`（相机光心对准）、`--speed-profile slow|dynamic`、`--controller decoupled|smooth|dynamic`、`--no-lift`（已在就绪位时跳过抬臂）、`--with-depth`（启用深度对齐校验）。正常退出按 `Ctrl+C` 即可。

### 4.3 单独检查 D435 与独立视觉节点（可选）

如需单独录包、标定或调试深度对齐视觉，可单独启动 RealSense 与 `observe_vision.sh`（默认域 76）：

```bash
# 终端 A：启动 D435 彩色与对齐深度
./piper_ws/camera_vision/start_camera.sh

# 终端 B：检查四色视觉或 ArUco 582
mkdir -p piper_ws/camera_vision/records
./scripts/observe_vision.sh --width-mm 114 --height-mm 80 --calibration config/rgb-1280x720.json
# 或 ArUco 582：
./scripts/observe_vision.sh --aruco-id 582 --width-mm 50 --height-mm 50
```

<a id="data"></a>
## 5 拍照、记录、回放和遮挡

终端 B 先加载 4.1 环境。单帧取图需要 A，相机位姿显示还需要 C。拍照写到单独目录，看到 image 与 info 两项才算成功。可用 Ctrl+C 结束显示。

```bash
shot=$(mktemp -d "$PWD/piper_ws/runtime/photo.XXXXXXXX")
script="$PWD/piper_ws/camera_vision/capture_real.py"
(cd "$shot" && python3 "$script")
python3 piper_ws/camera_vision/view_rgb_depth_pose.py
```

**录包**　保留 A，在另一终端加载 4.1 环境。先静止，再移动板，短时间遮挡后恢复。用 Ctrl+C 正常结束写盘，保存输出的绝对路径。留意磁盘剩余空间。旧 record_static.sh 和 record_dynamic.sh 固定域 0，当前使用域 76 的 rosbag2。

```bash
mkdir -p "$PWD/piper_ws/camera_vision/bags"
bag="$PWD/piper_ws/camera_vision/bags/board-$(date +%Y%m%d-%H%M%S)"
echo "$bag"
ros2 bag record -s sqlite3 -o "$bag" \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw \
  /camera/camera/aligned_depth_to_color/camera_info
ros2 bag info "$bag"
```

**离线复算**　可在上面同一终端运行。新终端先把 bag 设为刚保存的绝对路径。正常复算、逐帧审计和人为遮挡分别写入 records 下的独立目录。遮挡示例需录制超过 7 秒。输出包括 measurements.csv、summary.json、calibration.json 和预览图。

```bash
test -d "$bag" && (
  export ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1
  export PIPER_VISION_ROOT="$PWD/piper_ws/runtime/vision"
  cd piper_ws/camera_vision || exit 1
  mkdir -p records
  cmd=(../pbvs_sim/.venv/bin/python -B vision.py --width-mm 114 --height-mm 80 --require-depth --bag "$bag")
  tag=$(date +%Y%m%d-%H%M%S)
  "${cmd[@]}" --label "paired-$tag"
  "${cmd[@]}" --all-rgb --label "audit-$tag"
  "${cmd[@]}" --mask 5 7 --label "mask-$tag"
)
```

如需按原节奏检查 ROS 消息，在两个新终端分别加载 4.1 环境，再各自执行 `export ROS_DOMAIN_ID=81`。终端一在根目录执行下列命令，终端二设置 bag 绝对路径后运行 `ros2 bag play "$bag" --rate 1`。回放结束后 Ctrl+C 关闭终端一。禁止在实机域回放。

```bash
export PIPER_VISION_ROOT="$PWD/piper_ws/runtime/vision"
cd piper_ws/camera_vision
mkdir -p records
../pbvs_sim/.venv/bin/python -B vision.py --width-mm 114 --height-mm 80 --require-depth --replay --seconds 0
```

<a id="calib"></a>
## 6 标定和独立识别

### 6.1 当前生效的手眼标定

实机默认读取 [handeye_ws/calibrations/piper_d435_eih.calib](handeye_ws/calibrations/piper_d435_eih.calib)（2026-12-29 基于 `pre_1_6_3` 正运动学与 27 组 11×8@15 mm 棋盘格样本经 `JOINT_OFFSET_LM` 求解，已在彩色光学系下表达，平移 `[-50.21, +30.97, +62.02] mm`、旋转 `[+0.41°, +0.84°, -89.94°]`、旋转 RMS `0.60°`）。只读核对加载矩阵：

```bash
cd /home/fec/piper-vision-servo
source piper_ws/runtime/install/setup.bash
python3 - <<'PY'
from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera
mat, desc = load_flange_from_camera('handeye_ws/calibrations/piper_d435_eih.calib')
print(desc)
print(mat)
PY
```

标定原理、硬件零偏说明与 TCP 实测方法见[手眼与几何说明](docs/calibration.md)。

### 6.2 ArUco 与棋盘格识别

只保留相机 A，另开终端加载 4.1 环境。ArUco ID 582 黑框边长示例为 50 mm，按实际测量填写。另一个同域终端用 `ros2 topic echo /hole_pose_in_camera --once` 或 rqt 查看 /aruco/debug_image。该输出不能直接代替四色板的 /vision/quality。

```bash
ros2 run piper_pbvs_ctrl aruco_target_node --ros-args \
  -p image_topic:=/camera/camera/color/image_raw \
  -p camera_info_topic:=/camera/camera/color/camera_info \
  -p target_id:=582 -p marker_size_m:=0.05
```

棋盘格只做视觉检查时，先停止其他视觉发布者。11×8 为内角点个数，边长单位为 mm。历史 20 mm 棋盘不能用于下节固定 15 mm 的求解脚本。

```bash
mkdir -p piper_ws/camera_vision/records
./scripts/observe_vision.sh --board 11 8 --square-mm 15 --seconds 60
```

### 6.3 一键高精度手眼标定（推荐）

使用 [start_handeye_calib.sh](scripts/start_handeye_calib.sh) 完成采集、求解与安全应用：
- 直接使用与实机一致的 `PiperKinematics(pre_1_6_3)` 正运动学，消除旧 URDF（`S-V1.6-3`）带来的约 10 mm Z 轴偏差；
- 默认适配 **12×9 方格（11×8 内角点）、15 mm** 棋盘格（如实测为 12×9 内角点，界面会自动提示改传 `--cols 12 --rows 9`）；
- 支持两种采集方式：**手动只读拖动**（`ConnectPort(piper_init=False)` 不上电）与 **`--auto` 保持使能低速球面轨迹自动拍照**（零手抖、零垂臂，按 `G` 启动、按 `Q` 随时停稳）；
- 求解器同时对比 `TSAI / PARK / HORAUD / ANDREFF / DANIILIDIS`、2D 重投影联合优化（`BUNDLE_LM`）及硬件零偏联合补偿（`--fit-joint-offsets` / `JOINT_OFFSET_LM`）。

```bash
# 1. 离线检查（不打开相机或 CAN）
./scripts/start_handeye_calib.sh --auto --check

# 2. 方式 A：严格只读手动拖动采集（适合示教模式手动摆 20-25 个姿势）
./scripts/start_handeye_calib.sh --cols 11 --rows 8 --square-mm 15

# 3. 方式 B（推荐）：保持当前已使能就绪位，先零运动预览，确认棋盘格位于 32-45 cm 画面中央后按 [G] 低速自动多角度拍照
./scripts/start_handeye_calib.sh --auto --cols 11 --rows 8 --square-mm 15

# 4. 离线求解（单目录支持 --drop-outliers；多组不同距离目录可联合 --fit-joint-offsets 补偿硬件零偏）
./scripts/start_handeye_calib.sh --solve handeye_ws/runtime/calib_YYYYMMDD-HHMMSS --drop-outliers
./scripts/start_handeye_calib.sh --solve handeye_ws/runtime/calib_dir1 handeye_ws/runtime/calib_dir2 --fit-joint-offsets

# 5. 确认精度满意后，自动备份旧文件并写入生效
./scripts/start_handeye_calib.sh --apply handeye_ws/runtime/calib_YYYYMMDD-HHMMSS
```

<a id="model"></a>
## 7 数据集、训练与导出

正常运行使用现有 best.onnx，无需重训。训练在独立临时工作目录进行，避免改写当前权重。新环境安装依赖需要网络和磁盘空间。不指定预训练权重时 train.py 从模型结构开始训练。下例只导出到训练目录，未替换现场模型。

```bash
cd /home/fec/piper-vision-servo
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
root=$PWD
work=$(mktemp -d "$root/piper_ws/runtime/training.XXXXXXXX")
echo "$work"
python3 -m venv --system-site-packages "$work/venv"
"$work/venv/bin/python" -m pip install -r requirements/training.txt
(
  cd "$work" || exit 1
  venv/bin/python "$root/piper_ws/pbvs_sim/dataset.py" &&
  venv/bin/python "$root/piper_ws/pbvs_sim/train.py" &&
  venv/bin/python "$root/piper_ws/pbvs_sim/export_model.py" runs/target_pretrained/weights/best.pt --size 192
)
```

<a id="debug"></a>
## 8 故障排查与结果索引

出现异常运动时请立即按物理急停或 `Ctrl+C` 停止脚本。

| 现象 | 首先检查 | 恢复原则 |
|---|---|---|
| `ros2` 找不到 `pbvs_live_*` | `ros2 pkg prefix piper_pbvs_ctrl`，确认加载 `piper_ws/runtime/install` | 新终端运行 `./scripts/build_runtime.sh` 并重新 `source` |
| 仿真启动前退出 | `xdpyinfo`、端口 11375、域 74 残留进程与锁 | 正常关闭旧仿真会话，不跨模式混跑 |
| 面板显示已到边界 / 无仿真画面 | 组合倾角是否触及逆解余量；`rqt_image_view` 域 74 与 `/pbvs/camera/image_raw` | 松开按键或按 `R` 回中；查看 RUN 目录 `sim.log` |
| `CUDA provider unavailable` | `nvidia-smi` 与 `piper_ws/pbvs_sim/runtime/ort-gpu` | 先切 CPU 对照；勿在同一环境混装 CPU 与 GPU 版 ORT |
| D435 开启深度报错或跌至 ~5 Hz | `Depth stream start failure`、USB 3.0 带宽与供电 | `start_live_track.sh` 默认 60 Hz 纯 RGB；仅确认 USB 3.0 稳定且确需深度校验时才加 `--with-depth` |
| 四色板把深色背景误检为目标 | 运行 `start_live_track.sh --show` 观察绿框与四色角点 | 确认运行最新 `pbvs_live_vision`（Top-6 候选 + 四色 HSV + 中心黑底校验）与 CUDA；悬停距保持 `0.38–0.42 m` |
| 实机重连瞬间机械臂轻微下坠 | 确认 CAN 桥接是否在已使能状态下重发 `MotionCtrl_1` | 统一使用 `pbvs_live_bridge` / `go_ready.sh`（检测到已处于 `CAN_CTRL` 且 6 轴已使能时自动跳过 `MotionCtrl_1`） |
| 向下追踪容易掉目标 | 检查 `--standoff` 与速度档 | 裸法兰 `--align tcp --tcp-z 0.0` 推荐 `--standoff 0.38`（ArUco）或 `0.40`（四色板），留足底边视野，并启用 `--speed-profile dynamic` |
| 独占锁被占用（`/tmp/piper-pbvs-owner.lock`） | 检查是否有未退出的 `start_live_track.sh` / `go_ready.sh` / `start_handeye_calib.sh` | 先正常结束已有进程，保证总线上仅有一个 CAN 控制主站 |
| 手眼对准存在偏置或标定残差偏大 | 检查相机支架是否松动、`tcp_z` 实测值与机械零偏 | 用 `start_handeye_calib.sh --auto` 重标并支持 `--fit-joint-offsets`，详见 [docs/calibration.md](docs/calibration.md) |
| 论文统计引用 | [仿真逐次验收](docs/regression/accept-20261216.txt) 与 [实验记录](docs/WORKLOG_PBVS_REAL.md) | 严格区分 Gazebo 仿真、理想闭环与实机实测数据 |

更多系统架构与参数表见 [docs/architecture.md](docs/architecture.md)，标定与几何定义见 [docs/calibration.md](docs/calibration.md)。
