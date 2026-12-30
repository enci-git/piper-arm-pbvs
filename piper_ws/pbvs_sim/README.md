# Gazebo 视觉伺服

[面板、自动验收和复算](../../TUTORIAL.md#gazebo) · [训练与导出](../../TUTORIAL.md#model)

从项目根目录运行 `./scripts/simulation.sh panel`（ROS 域 74，端口 11375），每次只运行一种模式。

- 相机机身和背板沿夹爪开合方向居中（`link6` 的 `Y = 0`），仅用于视觉显示，不计入动力学或碰撞验收。
- Gazebo 腕部相机独立使用本目录下的固定标定 [sim_mount.calib](sim_mount.calib)，与实机手眼标定解耦。
- 加载 ROS 与 `piper_ws/runtime/install` 环境后，在本目录执行 `python3 -B -m unittest check_scene check_panel` 验证场景与面板逻辑。
