# PiPER + D435：实物视觉、手眼标定与Gazebo PBVS
环境：Ubuntu22.04 x86_64 / ROS2 Humble / Python3.10 / Gazebo Classic11。
先安装ROS Humble并配置apt源，已有环境无需重装。克隆到任意目录，在仓库根目录：

    bash scripts/install_dependencies.sh all
    bash scripts/setup_python.sh
    source /opt/ros/humble/setup.bash
    # rosdep未初始化过才执行一次：sudo rosdep init
    rosdep update
    bash scripts/build.sh all

all可换real或sim。安装失败先处理具体缺失包，不能忽略错误继续运行。
源码已含精选上游包，无需子模块。模型已提供，无需先训练。
首次编译前不要source不存在的工作空间install/setup.bash。

## 实物视觉
Ubuntu桌面终端1：

    bash piper_ws/camera_vision/start_camera.sh

终端2：

    bash piper_ws/camera_vision/run_live_view.sh

持续识别，关窗或Ctrl+C结束视觉。默认四色中心间距114x80 mm。
/vision/target_pose_camera为相机光学坐标系PoseStamped(米/四元数)。
另有/vision/target_valid、/vision/target_state和标注图。
示例内参位于piper_ws/camera_vision/config/rgb-1280x720.json；换相机必须验证/替换内参。
深度当前只用于对照，不融合进最终PnP。模型并非通用物体6D识别。

## 机器人只读反馈
机械臂独立供电，USB-CAN直通Ubuntu。can0为DOWN时：

    sudo ip link set can0 type can bitrate 1000000
    sudo ip link set can0 up
    bash handeye_ws/tools/start_robot_feedback.sh

另开终端：

    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=0
    ros2 topic echo /handeye/joint_states sensor_msgs/msg/JointState --once
    ros2 run tf2_ros tf2_echo base_link link6

使用旧版模型，数据过期停止发布。CAN重插后停止旧进程再重启。
此入口不使能、不运动。关闭CAN不等于机械臂急停/断电。
官方piper部分launch默认自动使能，实物使用前阅读上游文档。
安装、编译及反馈入口不自动发送运动指令。

## 手眼标定
见docs/HANDEYE.md。当前未完成最终实物手眼标定，没有可直接使用的实物矩阵。
相机和CAN必须稳定共存后再采样。运动需通过已验证的控制方式，只读工具不控制姿态。

## Gazebo仿真
Ubuntu桌面：

    cd piper_ws/pbvs_sim
    bash start_sim.sh
    source sim_env.sh
    ros2 control list_controllers
    gzclient &
    # 控制器active后：
    PBVS_BACKEND=openvino bash run_trial.sh 0.035 demo01

相机画面：ros2 run rqt_image_view rqt_image_view，选择/pbvs/camera/image_raw。
结束：bash stop_sim.sh。仿真ROS域74，Gazebo端口11375；实物ROS域0。
Gazebo相机需要有效图形渲染。仿真运动程序不能直接当作实物控制程序。

## 可选训练
默认仅需best.onnx。训练源码和best.pt保留，训练集及官方预训练权重不随仓库提供。
CPU训练依赖示例：

    piper_ws/pbvs_sim/.venv/bin/python -m pip install torch==2.5.1 torchvision==0.20.1 --index-url https://download.pytorch.org/whl/cpu
    piper_ws/pbvs_sim/.venv/bin/python -m pip install -r requirements/training.txt

## 发布内容
piper_ws/src含piper、piper_msgs、piper_description、piper_gazebo。
camera_vision为实物视觉，pbvs_sim为仿真及共享检测，piper_control为仿真运动。
handeye_ws含easy_handeye2及只读反馈工具。原旧自写手眼自动运动实验未收录。
排除MuJoCo、MoveIt、空组织包、录包、日志、训练集和构建产物。
本机例程存在相机与CAN共存时的视频超时/xHCI错误，尚未解决。
实物PBVS闭环、TCP标定和MoveIt路径规划尚未集成。
许可证与模型来源见THIRD_PARTY.md；新增代码许可证由发布者选择。
检查结果见docs/VALIDATION.md。
