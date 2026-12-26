# 四色板控制迁移记录 · 2026-12-16

> 本文保留 12 月 16 日的验证范围。12 月 26 日已将反向预测和受限关节求解提取到 [dynamic.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/dynamic.py)。当前控制路径见[系统架构](architecture.md)。

已在 piper_ws/runtime/install 更新 piper_pbvs_ctrl。没有运行实机、连接 CAN 或修改现场许可。旧 ArUco 节点、相机居中模式和离线旧算法保持独立。以下验证仅覆盖软件。

## 迁移范围

- [tracking.py](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/tracking.py) 由 Gazebo 和实机共用。包含周期运动拟合、静止抑噪、姿态滤波、三帧大角度确认、帧龄预测、速度前馈、加权阻尼逆解和关节加速度限制。
- [Alignment](../piper_ws/src/piper_pbvs_ctrl/piper_pbvs_ctrl/alignment.py) 在曝光时刻插值关节反馈，结合原手眼参数将四色板转换到基座系。红绿蓝黄依次对应左上、右上、右下、左下。假设板正 Z 指向远离镜头的一侧，目标 TCP 为板中心减去沿板正 Z 的悬停距离。工具姿态为板姿态乘以光学系到工具的旋转。现场尚需核对法向、孔中心、工具轴以及相机安装是否改变。
- 默认 [shadow.yaml](../piper_ws/src/piper_pbvs_ctrl/config/shadow.yaml) 使用 alignment。50 Hz、22 ms 额外提前量、0.29 m 悬停、模型 TCP 0.1358 m。保留影子限速 0.06 m/s 和 0.35 rad/s。实机规划使用单周期步长、笛卡尔加速度限制和 0.05 rad 关节余量。未照搬 Gazebo 的 60 ms 插值时长、起始关节或虚拟相机参数。
- 首次需两帧确认。未确认时影子停止生成候选。执行阶段丢失确认会终止当前会话，不自动复动。独立监督仍检查未滤波的几何目标和实际量化指令。
- 原标定文件 ~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib 与仓库备份 SHA256 一致。追加一次历史 D435 光学转换，平移约为 [-60.815, 31.073, 62.426] mm。alignment 拒绝哈希不匹配的文件。现场模板预填控制器名、光学帧和外参，其他参数仍需现场验证。控制入口使用获批的 site.yaml，额外比对该矩阵。未配置 controller 的历史配置沿用 legacy，不会被自动升级。
- 下一步为只读和影子验证，见[硬件说明](../TUTORIAL.md#robot)。影子参数不作为现场许可。现有限速低于动态考核目标，未验证 0.1 m/s 的实机跟随。

## 复测

从包目录运行 `OPENBLAS_NUM_THREADS=1 python3 -m pytest -q test`。test_alignment.py 使用同一手眼矩阵合成观测和反算目标，假定候选立即执行。三轴 30 组正负 11–15° 静态扰动在 3 秒内均进入阈值并保持到 3.58 秒。峰值 35 mm/s、20 ms 图像延迟的正弦测试均值 0.681 mm，最大 3.246 mm。该测试不能衡量标定误差、实际机械响应、碰撞风险或实机精度。

与 12 月 15 日 accept.nsCCrMB4 保存的优化代码在 180 组确定性输入下比较运动拟合和控制输出，绝对容差 1e-12 内一致。仿真离线 check_servo.py 通过 6 项。未重新启动 Gazebo。域 98 的合成 ROS 测试生成 49 条影子候选，失去有效观测后停止追加，未创建运动发布器。沙箱网络受限，仅验证同进程通信。
