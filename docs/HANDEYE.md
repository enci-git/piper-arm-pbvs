# 手眼标定
先验证真实关节反馈、base_link到link6、图像/camera_info均持续更新。
相机固定于末端，标记固定在环境；相机安装和底座位置保持不变。
ARUCO_ORIGINAL字典，ID582。0.05改为实测黑色外框边长(米，不含白边)。
新终端source ROS和本仓库handeye_ws/install/setup.bash，ROS_DOMAIN_ID=0。

    ros2 run aruco_opencv aruco_tracker_autostart --ros-args -p cam_base_topic:=/camera/camera/color/image_raw -p marker_size:=0.05 -p marker_dict:=ARUCO_ORIGINAL -p publish_tf:=true
    ros2 topic echo /aruco_detections --once

确认实际marker帧名，替换下方marker_582：

    ros2 launch easy_handeye2 calibrate.launch.py name:=piper_d435_eih calibration_type:=eye_in_hand robot_base_frame:=base_link robot_effector_frame:=link6 tracking_base_frame:=camera_link tracking_marker_frame:=marker_582

相机内部TF应连通光学帧，避免camera_link出现重复父节点。
使用已验证的控制/示教方式低速换姿态，停稳1-2秒后Take Sample。
面板未集成PiPER自动运动规划；只读反馈不使能或运动。
采20-25组多轴姿态，保存Samples，再Compute和Save，用独立新姿态验证。
关闭标定程序及临时TF后发布：

    ros2 launch easy_handeye2 publish.launch.py name:=piper_d435_eih

结果link6到camera_link；夹爪对准仍需TCP和期望相对位姿。
