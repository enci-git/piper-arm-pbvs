# 故障排查

运动状态未知时先执行现场独立保护。下面的检查都不要求发布运动指令。

| 现象 | 首先检查 | 恢复原则 |
|---|---|---|
| ros2 找不到 pbvs_runtime | ros2 pkg prefix piper_pbvs_ctrl，检查是否加载 runtime/install | 新终端重新构建并加载指定前缀 |
| 仿真启动前退出 | xdpyinfo、端口 11375、域 74 节点、旧 Gazebo 和锁 | 由所属会话正常关闭，不按名称批量杀进程 |
| 面板显示已到边界 | 组合倾角和位置可能先触及关节或高度限制 | 松开按键，反向移动或按 R 回中。先从中心逐轴测试 |
| 仿真提示 expected original piper_d435_eih.calib | 比较仓库与 RUN 内 handeye_ws/calibrations 的标定文件哈希 | 核对版本和换行，保留原始标定，不跳过校验 |
| 没有相机画面 | rqt_image_view 的域、传输配置、/pbvs/camera/image_raw | 检查 RUN 下 sim.log，区分仿真腕部相机和 D435 |
| CUDA provider unavailable | nvidia-smi、.venv 和 runtime/ort-gpu、servo.log | 先切 CPU 对照；不要混装两个 ORT 到同一环境 |
| 动态误差长尾 | results/metrics.txt 的过期采样、图像间隔、sim Hz、TF 等待 | 固定轨迹、时钟、增益和提前量，比较 shm/default |
| D435 只有 RGB | 对齐深度、profile、QoS、相同 stamp、深度尺度和 USB 供电 | 严格许可栈不可取消深度门控；实用追踪 `start_live_track.sh` 默认 60 Hz 纯 RGB（规避 `Depth stream start failure` 与 5 Hz 掉帧），需深度时再传 `--with-depth` 并核对 USB 3.0 |
| 四色板把背景深色物体误检为目标 | 用 `start_live_track.sh --show` 查看检测框与四色角点 | 确认运行最新 `pbvs_live_vision`（Top-6 候选 + 四色 HSV + 中心黑底校验）与 RTX 3060 CUDA；若距离过远导致色块像素过小，适当缩小 `--standoff`（建议 0.35–0.42 m） |
| 实机重连瞬间机械臂轻微下坠 | 查看 CAN 桥接是否在已使能状态下重发 `MotionCtrl_1` | 使用 `pbvs_live_bridge` / `go_ready.sh`（检测到已处于 `CAN_CTRL` 且 6 轴已使能时自动跳过 `MotionCtrl_1`）；不要重复发送复位指令 |
| 目标向下移动时机械臂跟不上 | 查看速度档与关节加速度限幅 | 使用 `--speed-profile dynamic`（已将 `max_ddq` 提升至 `6.5·dt` 并降低姿态权重至 `0.11` 优先保证平移）；检查 `J2/J3` 是否接近软限位 |
| WAITING、日志空 | /vision/quality、/pbvs/measured/joints、ROS 时钟、frame_id、深度差、插值区间 | 排除冻结、时钟漂移、反向坐标及数据积压，禁止补零或重打时间戳 |
| 手眼不一致 | link6 定义、光心偏移、矩阵方向、板点序、TCP | 在固定目标多姿态下独立复核，禁用旧外参回退 |
| 旧 launch 报 retired | 确认使用文档中的新入口 | 不从旧 build/install 手动启动驱动 |
| duplicate owner、锁失败 | 是否仍有 receive、旧标定接收器或前次 owner | 停止对应会话并查明所有权，不删除锁绕过检查 |
| 许可文件不存在或拒绝 | 缺现场验收、权限、配置、映射、驱动状态 | 保持禁用，核对签批记录；不要复制测试夹具 |
| STOP 未确认 | 检查独立保护、负载支撑及真实关节状态 | 禁止重新授权。确认停稳和原因后按安全手册复位 |

保留终端日志、运行目录、参数摘要、时间源、故障前后的反馈与目标。报告问题时标明自动、面板、影子或实际设备，以及统计的时间段和分母。

## 启动反馈

接机并确认通道后单独运行 `python3 scripts/inspect_feedback.py --channel can0`。仅接收报文，结束后释放接口。查看 startup_diagnostics 和 last_planning_issues。

- 超出现场或模型限位时核对固件、安装和零位。J2 负角、J3 正角即使位于影子预览区也不能用于正式运动，单次读数不能证明零点错误。
- 落入规划余量表示仍在模型内，但距离边界太近。普通跟随沿用 0.05 rad，约 2.865°。显式初始化时仅 J2 下界和 J3 上界允许从合法零位向内回位，无需先人为偏转该角度。不裁剪实测角度。
- 退出示教超时时核对 0x2A1、驱动状态和反馈时间。程序不会重复发送退出或使能请求。中断后检查设备及停止锁存。
