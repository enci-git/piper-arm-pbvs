# Gazebo 视觉伺服

[面板、自动验收和复算](../../TUTORIAL.md#gazebo) · [训练与导出](../../TUTORIAL.md#model)

从项目根目录运行 `./scripts/simulation.sh panel`。域 74，端口 11375。不要同时启动旧版脚本。

机身和背板沿夹爪开合方向居中（link6 的 Y=0）。按照片估算机身前面中心为
[−59, 0, 67] mm。连接臂、托板、背板和螺钉仅用于显示，不计入动力学或碰撞验收。
Gazebo 的通用 RGB-D 传感器使用仓库手眼标定换算出的彩色光学系，光心约为
[−60.81, 31.07, 62.43] mm。启动器将标定备份复制到独立运行目录，哈希不符时停止。
加载 ROS 和 runtime 环境后，在本目录用系统 Python 执行
`python3 -B -m unittest check_scene check_panel check_servo` 检查安装和伺服。
