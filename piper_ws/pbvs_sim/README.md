历史组件说明：旧主目录路径及历史实验描述仅供参考，以仓库根目录README为准。

# PiPER 眼在手 Gazebo 仿真

工作目录为 `~/piper_ws/pbvs_sim`。仿真使用 ROS 域 74 和 Gazebo master 端口 11375。
相机外参通过固定 URDF 关节定义，初始位姿、模型几何和角点顺序在 `scene.py` 中。
靶标的四个物理点依次为红、绿、蓝、黄方块的中心。光学坐标系遵循 X 右、Y 下、Z 前。
期望相机距靶标原点 0.29 m，姿态保持与靶标坐标系平行。

## 启动与运行

```bash
cd ~/piper_ws/pbvs_sim
./start_sim.sh
source sim_env.sh
.venv/bin/python pbvs.py --seconds 60 --enable-motion
```

省略 `--enable-motion` 可只处理视觉数据。ROS 输出为
`/pbvs/target_pose_camera` 和 `/pbvs/target_pose_base`。
关节指令发给 `/arm_controller/joint_trajectory`。推理默认读取 `runs/target_pretrained/weights/best.onnx`。
Gazebo 相机需要可用的 X 显示，即使不启动 gzclient。

## 测试与复训

```bash
PBVS_BACKEND=openvino ./run_trial.sh 0.035 slow_demo
./run_trial.sh 0.100 fast_demo
source sim_env.sh
python3 dataset.py
.venv/bin/python train.py
.venv/bin/python export_model.py runs/target_pretrained/weights/best.pt
```

测试先回到基准姿态，再依次运行静态偏移、运动中跟随、靶标离开视野、重新入镜。
`results/` 保存相机估计、运动真值、日志和误差统计。Gazebo 真值只供测试统计。
训练依赖位于 `.venv`，使用 Python 3.10、PyTorch 2.5.1 CPU、Ultralytics 8.3.228、
OpenCV 4.11 和 NumPy 1.26。提供官方 `yolov8n-pose.pt` 时使用预训练权重迁移，
否则用同一网络结构随机初始化。训练会在 `runs/` 下创建新结果目录。

该模型面向仿真彩色定位靶标。实物阶段需要 D435 实际内参与手眼标定、实物标注数据
及相应的 PiPER 指令接口。当前预期观察距离并非销钉插入控制。

## 虚拟机阶段验收

- 测试 `cpu_demo` 使用 320×240 眼在手 RGB 图像、YOLOv8n-Pose 的 192 输入 ONNX 模型和 OpenVINO CPU。
- 0.035 m/s 峰值速度的正弦扰动阶段，18/18 个匹配的处理帧得到有效位姿，跟踪指令约 1.31 Hz（墙钟）。
- 该阶段 PnP 对真值误差中位数 1.81 mm / 0.82°。相机实际沿横向移动 56.3 mm，任务空间动态误差中位数 23.94 mm / 7.21°。
- 靶标出画阶段，0/9 帧输出有效目标，最后一仿真秒相机位移小于 0.01 mm。回到视野后约 1.96 s 获得首个有效位姿，约 3.30 s 恢复运动。
- 静态偏移阶段的最后一个仿真秒，位置和姿态误差中位数 9.23 mm / 2.09°。
- `stable_fast` 是 0.100 m/s 峰值压力测试。动态误差中位数 27.99 mm / 2.76°，横向跟随明显滞后，保留原始日志。
- 真实 D435 接入、实物手眼标定、10 Hz、完整 ±15° 和 30 次重复试验留待实物阶段测量。

## TCP 对准更新
控制点为 piper_tcp，位于 link6 的 [0, 0, 0.1358] m，两指之间的名义中心。
TCP +Z 为夹爪伸出方向。期望 TCP 位于靶标前方 0.29 m，前向轴与目标接近轴平行。
相机到末端的 URDF 固定变换作为仿真手眼外参。真实 TCP 与外参需要实测标定。
pbvs.py 的误差、雅可比和 CSV 已切换到 TCP，evaluate.py 同时支持历史相机日志和新 TCP 日志。
静态基准验证见 results/tcp-final.csv，8 mm 横向阶跃见 results/tcp-step.csv。
较大初始偏差测试出现平面 PnP 姿态跳变，仍需扩大测试范围并改进估计。

## 低帧率修复复测 improved02
run_trial.sh 默认使用 best.onnx，PBVS_BACKEND=openvino 因而实际生效。
启动等待上限为 60 秒。丢失超时按推理耗时自适应，轨迹时长按推理周期调整。
角点搜索适当扩大，保留颜色与 PnP 几何检查。退出时等待并清理推理进程。
0.035 m/s 试验动态指令 3.27 wall Hz，TCP 动态位置误差中位数 12.65 mm，
Y 同步相关系数 0.89。隐藏末秒位移小于 0.01 mm，
重新入镜首个位姿 0.82 wall s，恢复运动 1.39 wall s。
尚有超调（TCP 横向范围 108.5 mm，参考 79.9 mm），仍需调参。

工作空间统一运行说明现位于 /home/fec/piper_ws/README.txt。2026-11-28清理了历史日志、缓存和过渡输出，详见camera_vision/analysis/cleanup-20261128.json。
