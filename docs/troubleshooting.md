# 故障排查

出现异常运动时请立即触发物理急停或按 `Ctrl+C` 停止脚本。以下排查均无需下发运动指令。

| 现象 | 首先检查 | 恢复原则 |
|---|---|---|
| `ros2` 找不到 `pbvs_live_*` | `ros2 pkg prefix piper_pbvs_ctrl`，确认加载的是 `piper_ws/runtime/install` | 新终端运行 `./scripts/build_runtime.sh` 并重新 `source` |
| 仿真启动前退出 | `xdpyinfo`、端口 11375、域 74 残留进程与锁 | 正常关闭旧仿真会话，不跨模式混跑 |
| 面板显示已到边界 | 组合倾角与位置可能先触及关节余量或高度限制 | 松开按键、反向移动或按 `R` 回中 |
| 没有仿真相机画面 | `rqt_image_view` 的域 74、传输配置与 `/pbvs/camera/image_raw` | 查看 RUN 目录下 `sim.log` |
| `CUDA provider unavailable` | `nvidia-smi` 与 `piper_ws/pbvs_sim/runtime/ort-gpu` | 先切 CPU 对照；不要在同一 Python 环境混装 CPU 与 GPU 版 ORT |
| D435 开启深度时报错或帧率跌至 ~5 Hz | `Depth stream start failure`、USB 3.0 带宽与供电 | `start_live_track.sh` 默认 60 Hz 纯 RGB；仅在确认 USB 3.0 稳定且确需深度校验时才加 `--with-depth` |
| 四色板把背景深色物体误检为目标 | 运行 `start_live_track.sh --show` 观察检测框与四色角点 | 确认运行最新 `pbvs_live_vision`（Top-6 多候选 + 四色 HSV + 中心黑底校验）与 CUDA；若距离过远导致色块像素过小，将 `--standoff` 调至 `0.35–0.42 m` |
| 实机重连瞬间机械臂轻微下坠 | 确认 CAN 桥接是否在已使能状态下重发 `MotionCtrl_1` | 统一使用 `pbvs_live_bridge` / `go_ready.sh`（检测到已处于 `CAN_CTRL` 且 6 轴已使能时自动跳过 `MotionCtrl_1`） |
| 目标向下移动时机械臂跟不上 | 检查速度档与软限位日志 | 使用 `--speed-profile dynamic`（已将 `max_ddq` 提升至 `6.5·dt` 并降低姿态权重至 `0.11` 优先保证平移）；检查 `J2/J3` 是否接近边界 |
| 提示独占锁被占用（`/tmp/piper-pbvs-owner.lock`） | 是否已有另一个 `start_live_track.sh`、`go_ready.sh` 或旧 CAN 进程在运行 | 先正常结束已有进程，确认总线上仅有一个 CAN 控制主站 |
| 手眼对准存在固定偏置 | 核对 `tcp_z`、标板实测中心距、相机支架是否松动以及当前手眼 RMS（历史值 15.57 mm） | 紧固支架后重新做高精度手眼标定与 TCP 测量，详见 [calibration.md](calibration.md) |
