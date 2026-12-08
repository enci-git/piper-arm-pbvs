# 发布整理与检查记录（2026-12-08）
本目录独立生成，原piper_ws和handeye_ws未修改、未删除。
保留4个PiPER包和2个easy_handeye2包；原官方包内容未编辑。
本目录从无build/install状态编译：
- piper、piper_msgs、piper_description、piper_gazebo：全部通过。
- easy_handeye2_msgs、easy_handeye2：全部通过。
- 自写Python语法、Shell语法：通过。
- 运行路径以仓库为根，不要求克隆至/home/fec。
- ONNX/OpenVINO模型加载及推理：通过。
- 零图端到端视觉检查：返回no_detection。检测器单独在零图仍可能给候选，故必须保留颜色/几何/PnP验证。
- 场景生成：通过，未引用原/home/fec/piper_ws/install。
- easy_handeye2及消息模块导入：通过。
检查使用现有Ubuntu22.04/Humble和既有Python推理环境，不是全新操作系统安装测试。
未重新安装apt/pip依赖，未启动Gazebo物理仿真、相机、机械臂或发送运动指令。
实物手眼标定、TCP、实物PBVS未完成。USB共存故障未解决。
发布前请选择新增代码许可证，保留第三方和模型许可说明。
