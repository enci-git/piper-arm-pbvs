# PiPER 视觉伺服操作教程

适用于本机 Ubuntu 22.04、ROS 2 Humble、Python 3.10 和当前四色板、ArUco 582 运行版。以下每个独立操作默认从项目根目录开始。**不要整页复制执行。第 4 节从只读检查开始，最后的 control 会让机械臂运动。当前没有已验收的现场运动配置。**

[系统架构与源码索引](docs/architecture.md) 对照自动仿真、面板和实机算法，并说明影子规划与正式运动的区别。

| 目的 | 从这里开始 | 是否连接设备 |
|---|---|---|
| 新机安装、编译、查看入口 | [1 环境](#setup) | 否 |
| 算法测试、轻量 ROS、视觉测试 | [2 离线验证](#offline) | 否 |
| 交互面板、动态跟随、连续 30 次、复算 | [3 Gazebo](#gazebo) | 否 |
| 相机、四色板或 ArUco、CAN、只读、影子、运动、停止与复位 | [4 实机](#robot) | 按步骤连接 |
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
ros2 run piper_pbvs_ctrl pbvs_runtime --help
ros2 launch piper_pbvs_ctrl observation.launch.py --show-args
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

在根目录运行。第一项是旧控制器的数值对照，第二项覆盖新版规划器、标定和监督逻辑，第三项使用私有话题合成反馈及视觉输入。看到 loss inhibits recording 表示无效观测后不再新增候选记录。

```bash
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
(cd piper_ws/src/piper_pbvs_ctrl && PYTHONPATH=. python3 -B scripts/run_benchmark.py)
(cd piper_ws/src/piper_pbvs_ctrl && OPENBLAS_NUM_THREADS=1 python3 -m pytest -q test)
ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 python3 -B tests/regression/shadow_ros.py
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

当前目标为非接触悬停。实机影子、现场配置模板和 Gazebo 的 TCP 悬停距离均为 290 mm。正式控制使用独立核准的现场配置。模型 TCP 偏置 135.8 mm 尚未精标。相机居中、销尖对孔和接触插入是不同实验。本版不执行插入或夹爪动作。现场风险评估和人员隔离参见 [OSHA 机器人安全资料](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4) 与设备手册。

| 终端 | 工作 | 切换模式时 |
|---|---|---|
| A | RealSense 相机 | 保留到确认停稳 |
| B | 图像、内参和话题检查 | 只观察 |
| C | 四色识别 | 只保留一个可信发布者 |
| D | receive 读取关节 | control 或 reset 前退出 |
| E | readonly → shadow → control | 退出前一个再开下一个 |
| F | 状态、记录和复核 | 不发送指令 |


**现场未验收。以下涉及设备的命令本次均未执行。** 本文把连接、只读、候选计算和运动分开。连接或使能、发运动指令均须另行获得现场授权。未接硬件时可做 4.1。开始前阅读[安全边界](docs/safety.md)。

### 4.1 环境与无设备演练

在仓库根目录运行 `./scripts/start_shadow.sh --check` 可离线检查影子配置和启动命令。接好 D435、确认 can0 已启动且没有其他相机、识别或 CAN 接收进程后，运行 `./scripts/start_shadow.sh`。默认使用 ArUco 582（黑框外边长 50 mm），四色板用 `--profile color`（114 × 80 mm）。该入口一次启动相机、识别、只读反馈和影子规划，替代分别启动这些组件。按 Ctrl+C 退出。候选保存在 `piper_ws/runtime/shadow-*.jsonl`，不会使能或驱动关节。

仅验证算法时，在仓库根目录运行 `./scripts/check_algorithm.sh`。它检查视觉、对准算法和域 98 的合成 ROS 跟随，不读取现场许可。

**每次到现场前先在仓库根目录离线检查。** 下面的脚本不会创建 ROS 节点、打开相机或连接 CAN。它检查运行环境、安装副本、手眼标定、检测器与模型、当前影子参数、现场配置和锁存目录。它不会修改设备状态或颁发运动许可。

```bash
./scripts/check_runtime.sh
```

退出码 0 仅表示已执行的离线项通过，未给关节值就不检查初姿。退出码 1 时查看 JSON 中的错误字段，构建或依赖异常时看终端提示。缺少 `/etc/piper-pbvs` 会报 `site_error`，缺少或无法写入 `/var/lib/piper-pbvs` 会报 `latch_error`。前者需要现场批准配置，后者需要服务账号具备建立与归档锁存的权限。已有锁存按 4.6 处理。不可用空文件代替配置或清除锁存。

首次安装和待填参数分类见[实机准备清单](docs/site-readiness.md)。本机调参草稿位于 `piper_ws/runtime/site.draft.yaml`，它属于本地运行文件，其他机器可用源码目录中的 `config/site.template.yaml` 建立单独草稿。草稿不是许可文件。用下列命令列出未填字段，完整后检查结构及标定一致性。影子配置可另存 YAML，并将同一路径传入影子节点的 `--config`。对比输出中的 shadow_settings 和 control_settings，正式控制及复位拒绝 `--config`。修改参数后停机复测，正式配置改动还需重新审核。

```bash
./scripts/check_runtime.sh --config piper_ws/src/piper_pbvs_ctrl/config/shadow.yaml \
  --site-draft piper_ws/runtime/site.draft.yaml
```

先按[安装说明](#setup)编译。之后每个新终端均先执行下列公共环境。不要加载旧工作区或其他机器人的 overlay。

```bash
cd /home/fec/piper-vision-servo
source /opt/ros/humble/setup.bash
source piper_ws/runtime/install/setup.bash
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1
ros2 pkg prefix piper_pbvs_ctrl
ros2 run piper_pbvs_ctrl pbvs_runtime --help
```

应定位到 piper_ws/runtime/install。以下演练临时切到 98 域并重映射到带时间戳的测试名称。只使用合成数据，无需接设备或安装现场权限。

```bash
ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 python3 -B tests/regression/vision_ros.py
ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 python3 -B tests/regression/shadow_ros.py
```

在已加载 runtime 环境的终端，从仓库根目录运行以下离线检查。无需启动相机、ROS 节点、CAN 或 SDK。

```bash
piper_ws/pbvs_sim/.venv/bin/python -B tests/regression/board_pose_test.py
ros2 run piper_pbvs_ctrl pbvs_runtime preflight --calibration "$PWD/handeye_ws/calibrations/piper_d435_eih.calib" --joints-rad 0 0 0 0 0 0
```

普通跟随预检输入六个零时预期退出码为 1。仅离线核对零位回位路径时，运行 `./scripts/check_runtime.sh --initialize --joints-rad 0 0 0 0 0 0`。省略 `--joints-rad` 仅查文件和锁存，不读取真实关节。输入值依次为 J1～J6 的弧度值。`model` 表示超出模型，`margin` 表示落在规划余量内。零位时 J2、J3 距模型边界不足 0.05 rad。若有已核准的现场配置，还会检查输入关节及 TCP 的现场范围。任何预检结果都不授权运动。缺少 /etc/piper-pbvs 时仍可进行纯视觉和已获准的影子验证。

合成 ROS 测试中看到 shadow candidates 及 loss inhibits recording，说明候选产生且无效观测后停止记录。不得将合成测试发布到运行中的实物域。

### 4.2 连接前检查

1. 按设备铭牌和厂家手册确认型号、固件、供电、负载、工具及 D435 序列号。记录安装方向、适配器标识、总线拓扑和急停验证记录。
2. 由现场负责人在设备隔离、负载有可靠支撑的状态下完成安装与接线。先验证不依赖上位机的保护与停止回路。单独连接相机也要检查支架、电缆余量、USB 带宽与供电。
3. 使用已批准的现场流程准备 SocketCAN。只在核准连接后用 `ip -details link show type can` 核对接口名称、状态和速率。SDK 0.6.2 中构造函数使用 1 Mbit/s，不能用该数字推断具体硬件的配置。对不上就停止。
4. 排除旧 piper_single_ctrl、其他 SDK 进程、示教、其他主站、回放和 bridge。新模式不需要 start_single_piper.launch.py。不要照抄历史实验里的使能命令。

### 固件与只读状态核对

本机 PiPER 固件 S-V1.5-8 对应 settings.kinematic_model 为 pre_1_6_3。S-V1.6-3 起对应 current。更换设备或升级后必须核对影子配置与独立现场配置。两套几何只改变 J2、J3 的固定坐标系，不改反馈、限位或标定。固件字段按 S-Vx.y-z 填写。核对 SDK 版本及协议兼容性后再验收。

在确认 CAN 接口并获准接收反馈后，先关闭其他 CAN 进程，再运行 `python3 scripts/inspect_feedback.py --channel can0`。该程序独占接收 5 秒，不发送报文。查看 status_hex、drive_status_hex、joint_deg_range 和 last_planning_issues。按本机 SDK V2，首字节 02 为示教模式，须确认退出后才能启动跟随。查看 startup_diagnostics 了解各关节角度、限位、规划余量及反馈延迟。estimated_move_seconds 是按最后一帧估算的回位时间，不代表已检查碰撞或已获准运动。没有故障位不能证明零点和限位合格。参见 [安全说明](docs/safety.md)。

settings.motor_replies 保存经核对的六条 0x473 原始回包，按 J1 到 J6 排列，每项是带引号的 16 位十六进制字符串。读取角度单位为 0.1°，速度单位为 0.001 rad/s。更换设备、更新固件或修改控制器参数后需要重新核对。现场角度范围必须在控制器与模型的交集内，现场速度不得高于任何关节的上限。回包不证明机械零位正确，也不授予运动许可。越界时保留原始反馈，不能用当前读数作为零点。

正式 control 通过现场许可与确认后，在独占锁内先被动接收两轮独立的关节、状态和六轴驱动报文，检查模式、初姿和现场工作范围。启动前检查失败时返回 startup_blocked，不构造 SDK，也不创建新的运动锁存。已有锁存依然阻止启动。通过后仍需原有停稳、观测与授权检查。不使用旧桥的急停恢复、循环使能、自动抬臂或 /joint_states 指令入口。

### 4.3 D435 与视觉

终端 A 加载公共环境后启动 D435。默认本机域 76，彩色 1280×720 和深度 640×480 均为 30 FPS，开启深度对齐。核对设备序列号、CameraInfo、同步帧率与时间戳。出现深度启动告警时检查实际同步帧和后续日志，不能只看启动信息。

```bash
./piper_ws/camera_vision/start_camera.sh
```

终端 B 依次检查，hz 用 Ctrl+C 结束。rqt 中选彩色图或 /vision/annotated_image。

```bash
ros2 topic list
ros2 topic echo /camera/camera/color/camera_info --once
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
ros2 run rqt_image_view rqt_image_view
```

仿真与实机使用同一份 `board_pose.py`。仿真保留原色相、邻域和最近点规则。打印板按 20 mm 色块、约 144 mm 板宽设计，结合颜色、连通面积、填充率和关键点距离选中心，拒绝截断、面积悬殊和非凸四边形。两者共用 IPPE、迭代回退、LM 精修、法向与连续性筛选。实机丢失或帧间隔超过 150 ms 后不用旧姿态选解。深度仍用于独立校验。观察 measurements.csv 的 status，`no_detection` 表示检测器无输出，`corner_refinement` 表示未获得四个可信中心，`pnp_rejected` 表示位姿未通过。保留原始 RGB 与对齐深度的录包，带标注的 latest.png 不用于计算准确率。

终端 C 的 ArUco 与四色入口二选一。ID 582 使用 DICT_ARUCO_ORIGINAL 和黑色外框实测边长，示例为 50 mm。由解码后的四角直接解算，沿用板坐标系 X 向右、Y 向下、正 Z 指向板后方。同帧对齐深度和质量信息经 /vision/quality 传入控制器。旧 /aruco/preview/pose 不能直接用于控制。

```bash
./scripts/observe_vision.sh --aruco-id 582 --width-mm 50 --height-mm 50
```

ArUco 影子验证在下文 shadow 命令添加 `--config piper_ws/src/piper_pbvs_ctrl/config/shadow_aruco.yaml`。现场 settings 使用 aruco_id、aruco_dict 和相等的 board_mm 两边，移除四色专用的 weights_sha256 和 confidence_gate。正式配置独立验收。识别成功不代表深度检查通过。合成测试可对 shadow_ros.py 添加 --aruco，仅使用隔离域 98。

终端 C 启动四色感知。下例使用历史板中心间距和示例内参，仅用于核验流程，设备更换前后必须按[标定说明](docs/calibration.md)重新确认。

```bash
mkdir -p piper_ws/camera_vision/records
./scripts/observe_vision.sh --width-mm 114 --height-mm 80 --calibration config/rgb-1280x720.json
```

脚本切到 piper_ws/camera_vision，强制深度配对，默认 CPU。检查 `ros2 topic echo /vision/quality --once` 的 source=live、frame_id、state=TRACKING、depth_status=valid、sync_dt_ms=0、stamp 和深度差。图像过期、回放、异常深度、错误坐标系均不应进入控制。记录保存在该目录的 records/时间标签 下。仅旧版独立查看器 run_live_view.sh 使用域 0，配套相机用 start_camera.sh --legacy-view，不能与实机流程混用。

### 4.4 读取机械臂反馈（Readonly）

以下部分从此开始需要另行批准实际 CAN 连接。终端 D 启动唯一只收反馈的进程。下例 can0 只在现场确认映射后使用。

```bash
ros2 run piper_pbvs_ctrl pbvs_runtime receive --channel can0
```

该入口只创建 python-can 接收器，过滤 0x2A5–0x2A7，不构造 SDK，不注册运动接口。应用层不调用 send；如果现场要求物理总线静默，还需硬件支持并验收 listen-only。终端 E 加载公共环境后执行：

```bash
ros2 topic echo /pbvs/measured/joints --once
ros2 topic hz /pbvs/measured/joints
ros2 launch piper_pbvs_ctrl observation.launch.py mode:=readonly
```

检查 joint1 到 joint6 顺序、弧度、时间戳持续增加，且与独立测量一致。终端 F 用 `ros2 topic echo /pbvs/runtime/status` 观察 READONLY 或 WAITING 和原因。只读不依赖标定，图像缺失会显示空帧龄。末端位置在影子模式由实测关节 FK 得到，不冒充固件末端反馈。

### 4.5 只计算候选指令（Shadow）

停止终端 E 的只读观察节点，保留 A、C、D。用经核验的标定替代示例。候选日志以独占新建方式写入，不会覆盖旧文件。

```bash
ros2 run piper_pbvs_ctrl pbvs_runtime shadow \
  --calibration "$PWD/handeye_ws/calibrations/piper_d435_eih.calib" \
  --output "$PWD/piper_ws/runtime/shadow-$(date +%Y%m%d-%H%M%S).jsonl"
```

alignment 影子模式允许 J2 下界、J3 上界附近的只读预览，J2 最低 −3°、J3 最高 +6°。此容差仅用于诊断。保留实测角度，越界轴的单步候选只能保持或向规划区内变化。状态为 SHADOW_PREVIEW，JSONL 含 diagnostic_only=true。不能据此判断可执行性或回放，也不会更改零点、正式控制或预检范围。

其他初姿越界时影子状态为 WAITING，查看 `reason`、`joints`、`q_rad` 和 `tcp`。不会生成候选或自动抬臂。仅在外部已验证的准备流程完成、收到合规反馈和新的有效观测后重新规划。正式控制在停稳后、发送 ready 前检查初姿，`initial_pose_blocked` 终止本次初始化。锁存和现场复位要求仍然适用。

也可使用 `ros2 launch piper_pbvs_ctrl observation.launch.py mode:=shadow calibration:="$PWD/handeye_ws/calibrations/piper_d435_eih.calib"`，二选一。记录包含单调时间、关节名、q、rad、duration 和空 speed_percent。检查目标移动方向、首次接近方向、速度和位姿连续性。遮挡后应停止追加记录。不要把日志作为可下发轨迹。日志为空时先看 WAITING。检查结束用 Ctrl+C 各自关闭。禁止用真实运动填补只读验证缺失。

**切换前复核**　固定目标板并核对 status 的 target 和 tcp。只移动目标板，检查目标变化方向和尺度，再遮挡目标，确认 WAITING 和日志停写。第一个终端中设置的环境变量不会自动传到另一个终端。以下命令仅在终端 F 读取刚生成的影子记录。

```bash
ros2 topic echo /pbvs/runtime/status --once
log=$(ls -t piper_ws/runtime/shadow-*.jsonl | head -n 1)
test -n "$log" && tail -n 3 "$log"
ros2 topic info /vision/quality --verbose
```

### 4.6 实机控制、停止与复位（Control）

启动脚本从正式配置读取目标类型、尺寸和切换许可。先用 `./scripts/start_control.sh --check` 离线检查。相机和对应的唯一视觉节点就绪、只读和影子进程退出并完成下文审核后，用 `./scripts/start_control.sh` 进入现场确认。

当 `allow_mode_switch: true` 时，正式控制在人工确认后自动识别示教、待机及 CAN MOVE J 状态，无需另加 `--switch-mode`。已就绪时不重复切换。`--check` 仅离线核对配置。实际切换沿用独立确认、新反馈与停稳检查，切换成功后接续控制。普通启动不执行使能或回位。旧版的急停复位和循环使能不沿用。

**零位与跟随的区别**。仅显式初始化允许 J2 从 0° 下界、J3 从 0° 上界向规划区内运动。六轴反馈必须满足现场和模型限位，所有阶段均检查 TCP 范围。J2 负值或 J3 正值不能视为零。到位并停稳后恢复普通跟随检查。只读报告中 `initialization_issues` 是回位检查，`last_planning_issues` 是普通跟随检查。

**可选初始化（仅模拟反馈验证）**。离线检查运行 `./scripts/start_control.sh --initialize --check`。实际控制入口加 `--initialize` 后先只读检查 CAN。J2、J3 在只读预览窗口内但未进入规划区时，六轴未使能且连续 2 秒未进入规划区就报告实测角度并退出。整个只读反馈检查最多等待 10 秒，不创建本次运动锁存，不请求使能。等待期间可按 Ctrl+C 退出。断流、故障、混合使能或超出预览窗口时停止。合规且停稳、回位路径采样通过后，才要求 ENABLE_MOVE_AND_TRACK 本地确认。确认后重新核对初姿。确认后可能在识别到目标之前就运动，回位后直接接续跟随。须先核对初姿、安装、全路径净空、负载、支撑和独立急停。视觉发布者必须已经就绪。不要和影子接收器同时启动。

目标来自 4800bd8 的 READY_POSE，六轴弧度为 [0, 1, -0.95, 0, 0.65, 0]。仅当六轴均为健康未使能且处于待机或 CAN 就绪时单次请求使能，已使能则跳过。若六轴均未使能且处于静止示教模式，先核对初姿、采样路径及切换权限，单次请求退出示教。等待新的待机或 CAN 就绪反馈并重新确认停稳，才允许请求使能。混合驱动状态、退出超时、越界和故障均阻止自动回位。切换模式后按新反馈确认停稳。五次插值根据起点计算时长，关节速度目标不超过 0.08 rad/s，SDK 百分比不超过 5%。程序检查采样 TCP 和关节限位，无法确认无碰撞。失败后检查锁存并按现场流程处理，不会自动解除急停。

离线复算工作范围可运行 `python3 scripts/estimate_workspace.py piper_ws/runtime/live-check.moJevN/status`。输入来自完整的 ROS 状态话题记录。输出包含估算 TCP 和规划悬停目标，每侧默认外扩 10 mm。实机路径、工装和制动余量需另行核验。


本仓库没有可用的实物运动预设。下述命令是未来现场验收入口，当前不可直接放行。

1. 先完成独立保护、负载、停止距离、故障应对、工作空间、标定与影子验证。确认当前固件的状态字、时间源和 SDK 停止语义。确认仅接受非接触悬停，未实现插入。
2. 参照 piper_ws/src/piper_pbvs_ctrl/config/site.template.yaml 填写 /etc/piper-pbvs/site.yaml，核实设备、标定和运动范围。无需审批文件或有效期，旧配置中的 expires_unix 会被忽略。目录与配置必须属 root，禁止组及其他用户写入，不允许符号链接。运行账号需有 /var/lib/piper-pbvs 的创建和归档权限。用普通用户启动，现场确认后才会进入控制流程。
   当前模板包含旧标定的 calibration_sha256 与换算矩阵。PARK 新标定使用彩色光学系，不再追加光学变换。现场须独立复核同一文件的摘要和 flange_from_optical 矩阵，更新经审核的现场配置并重新验收。核对板尺寸、相机内参和模型摘要、置信度、TCP、悬停距离、速度、关节及工作空间限制。默认影子限速 0.06 m/s 低于任务书动态目标，不能直接当作实物许可。以下只查询文件。

   ```bash
   cat piper_ws/src/piper_pbvs_ctrl/config/site.template.yaml
   sha256sum handeye_ws/calibrations/piper_d435_eih.calib ~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib
   sha256sum /etc/piper-pbvs/site.yaml
   ```

3. 停止 receive、shadow、只读节点及其他控制程序，保留相机和唯一的可信 /vision/quality 发布者。确认编号和固件。控制 owner 独占 SDK，自己采集反馈，无需旧驱动。系统不自动解除急停，普通控制不自动使能。默认要求健康 CAN MOVE J 状态、六轴已获许可且停稳。可选切换的条件与风险见[安全说明](docs/safety.md#可选模式切换)。无法确认时禁止继续。
4. 获得本次实物运动的独立授权后，使用本地非 root 终端运行 `ros2 run piper_pbvs_ctrl pbvs_runtime control`。核对显示的序列号、通道、固件及倍率，在 30 s 内手动输入一次性确认短语。启动会建立持久锁存。第一份候选仅用于进入授权状态，下一份新指令才有机会执行。**确认后可能发生运动，不再有第二次提示。**
5. 正常结束用 Ctrl+C。父进程撤销输入，子进程收到退出请求后如已授权则请求 SDK 快速停止，再检查实际反馈。该实现没有经实测的缓停或安全等级。没有 STOP_CONFIRMED 时按未停稳处理，必要时使用现场独立硬件保护。确认实际停稳后再关闭视觉与相机。
6. 故障或退出后停留锁存。排除原因，确认人员、支撑、设备状态和通讯安全后，另行授权 `ros2 run piper_pbvs_ctrl pbvs_runtime reset`。仅用于停稳复核并归档软件锁存，仍会连接 SDK；不恢复使能、不复位硬件急停、不续跑。没有稳定反馈时禁止手工删除锁存。再次进入控制必须重新授权。

具体阈值、复测和回退见[参数手册](docs/parameter_tuning.md)。任何步骤没有现场依据都只运行离线和影子流程。

### 4.7 实用一键实机动态追踪（start_live_track.sh，已实机验证）

融合 `4800bd8` 启动抬臂流程与 60 Hz 纯 RGB 低延迟视觉（`pbvs_live_vision`，四色板自动启用 RTX 3060 CUDA + Top-6 多候选四色 HSV 防误检，ArUco 582 亚像素检测）、50 Hz 位置优先有界解耦控制（`pbvs_live_track`）及轻量护栏 CAN 桥接（`pbvs_live_bridge`）。允许从自然待机位（含 `J2 ≈ -2°`、`J3 ≈ +4°`）退出示教、确认 6 轴使能与 `CAN_CTRL` 后余弦抬臂至就绪位，已使能重连不掉臂；使用专用话题 `/pbvs/live/measured_joints` 与 `/pbvs/live/joint_cmd`（不发布到 `/joint_states`），丢目标平滑减速原地保持并在重现后恢复跟随。

```bash
# 离线检查（不连接 CAN 或相机）
./scripts/start_live_track.sh --check --target color
./scripts/start_live_track.sh --check --target aruco

# 现场干跑（仅使能抬臂 + 视觉识别，不发追踪指令）
./scripts/start_live_track.sh --target aruco --speed-profile slow --dry-run

# 四色板实机动态追踪（推荐：法兰中心对准、400 mm 黄金悬停距离、带实时标注窗口）
./scripts/start_live_track.sh --target color --speed-profile dynamic --align tcp --tcp-z 0.0 --standoff 0.40 --show

# 二维码 ArUco 582 实机动态追踪（290 mm 悬停，带实时标注窗口）
./scripts/start_live_track.sh --target aruco --speed-profile dynamic --align tcp --tcp-z 0.0 --standoff 0.29 --show

# 单独平稳回居中就绪位 [0, 57.3°, -54.4°, 0, 37.2°, 0]
./scripts/go_ready.sh
```

常用参数：`--tcp-z 0.1358`（安装夹爪/销钉后按实测法兰到销尖长度填写）、`--align camera`（相机光心对准）、`--speed-profile slow|dynamic`、`--controller decoupled|smooth|dynamic`、`--no-lift`（已在就绪位时跳过抬臂）、`--with-depth`（启用深度对齐校验）。离线合成闭环回归：`ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 python3 -B tests/regression/live_track_ros.py`。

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

### 6.1 复用当前手眼参数

日常无需重标。核对相机与工具未重新安装，检查两份文件摘要均为 d1ec9f8483a19459b315523f95de8a13347287a635729d5e680ace3a2156b52d。加载器已经补过一次光学转换。下列检查只读取文件。

```bash
cd /home/fec/piper-vision-servo
source piper_ws/runtime/install/setup.bash
python3 - <<'PY'
from piper_pbvs_ctrl.runtime import alignment_camera, D435_PATH
print(alignment_camera(D435_PATH))
print(alignment_camera('handeye_ws/calibrations/piper_d435_eih.calib'))
PY
```

平移约为 [−60.81, 31.07, 62.43] mm。历史样本一致性 RMS 15.57 mm 和 2.38°，实际销尖偏差仍需测量。TCP 标定方法见[几何说明](docs/calibration.md)。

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

### 6.3 单独采集和求解新标定

仅用于新增实验。保留 A 和 D，关闭控制、影子及其他机械臂 TF。各终端加载 4.1 环境。终端 E 启动下列 TF，在终端 F 用 `ros2 run tf2_ros tf2_echo base_link flange` 确认变换持续更新，Ctrl+C 退出查看。

```bash
ros2 launch piper_pbvs_ctrl flange_tf.launch.py
```

固定棋盘。以下从根目录导入只读采样函数，在 ROS 初始化前设置两个话题重映射。使用 python3 -c 保留终端输入。每次由现场人员按批准流程调整姿态并停稳后，按 Enter 采集，至少 15 组，覆盖多轴旋转，最后 3 组留作验证。输入 q 回车退出。采样程序不会控制机械臂。

```bash
mkdir -p handeye_ws/runtime
samples=$(mktemp -d "$PWD/handeye_ws/runtime/chess.XXXXXXXX")
echo "$samples"
PYTHONPATH="$PWD/piper_ws/src/piper_pbvs_ctrl/scripts:${PYTHONPATH:-}" \
python3 -c 'import sys
from pathlib import Path
from handeye_calibrate import capture
folder = Path(sys.argv.pop(1))
capture(folder)' "$samples" --ros-args \
  -r /camera/color/image_raw:=/camera/camera/color/image_raw \
  -r /camera/color/camera_info:=/camera/camera/color/camera_info
```

停掉采集和 TF 后可离线计算。在同一终端执行，或重新指定 samples 的绝对路径。输出 calibration_candidates.json，比较 TSAI、PARK、HORAUD 及留出误差。不要用它覆盖当前 .calib。当前 alignment 绑定了原文件摘要，新标定需单独验证和更新配置。

```bash
python3 piper_ws/src/piper_pbvs_ctrl/scripts/handeye_calibrate.py solve --dataset "$samples"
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
## 8 故障定位与结果索引

| 现象 | 优先排查 |
|---|---|
| 找不到包、启动旧节点 | 新终端加载 runtime/install，检查 `ros2 pkg prefix piper_pbvs_ctrl`。旧 piper_ws/install 不用于实机 |
| 仿真启动失败 | 查看 RUN 下的 sim.log、桌面显示、端口 11375 和域 74。不要全局终止其他会话 |
| 图像黑屏、无有效目标 | 检查话题前缀、1280×720 内参、颜色顺序、深度对齐、图像帧龄与 QoS |
| 一直 WAITING | 查 /pbvs/runtime/status 的 reason、关节时间戳、图像前后是否有两帧反馈、法向与标定摘要 |
| 候选角度异常 | 停在影子模式，核对关节顺序、固件模型、手眼方向、TCP 和板的负 Z 悬停方向 |
| 现场配置缺失或锁存 | 不跳过检查，不手工删锁。按 4.6 核对停稳与现场复核流程 |
| 论文统计 | [逐次结果](docs/regression/accept-20261216.txt) 和 [软件验证](docs/alignment.md)。不要混用仿真、理想闭环和实测数据 |

补充资料见[参数表](docs/parameter_tuning.md)、[故障表](docs/troubleshooting.md)、[架构](docs/architecture.md)和[安全边界](docs/safety.md)。

### 离线复核历史开机姿态

在仓库根目录执行以下命令，只读取已有的静止记录，不打开 CAN。旧记录没有末帧时，仅在六轴各自的最小值与最大值完全一致时使用该姿态。

```bash
python3 scripts/inspect_feedback.py --channel can0 --recorded piper_ws/runtime/field.Kd25JKgA/standby-check.json
```

开机只读预览窗口允许 J2 到 −3°、J3 到 +6°。在窗口内但超出正常规划范围时，offline_path_check 对起点至 READY_POSE 的关节直线等距采样，包含两端。计数代表几何采样点，不是持续时间、实测运动或碰撞检查。发现越界返回非零状态，不会发送任何指令。
