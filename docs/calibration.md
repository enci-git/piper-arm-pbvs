# 手眼标定、工具 TCP 与目标几何

2026-12-30 · 标定命令见 [TUTORIAL.md §6](../TUTORIAL.md#calib)

## 1. 当前生效的实机手眼标定

- **生效文件**：[handeye_ws/calibrations/piper_d435_eih.calib](../handeye_ws/calibrations/piper_d435_eih.calib)（已同步至 `~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib`）
- **坐标系方向**：`link6 ← camera_color_optical_frame`（已在彩色光学系下直接表达，`handeye_loader.py` 加载时**不再**重复右乘 `camera_link → optical` 变换）
- **标定数据与结果（2026-12-29）**：
  - 使用 [start_handeye_calib.sh](../scripts/start_handeye_calib.sh) `--auto` 在 57 cm（12 组）与 38 cm（15 组）两个固定棋盘格位置（`11×8` 内角点 / `12×9` 方格、`15.0 mm`）采集共 **27 组**静止同步样本，采用与实机 `S-V1.5-8` 固件一致的 `PiperKinematics(kinematic_model='pre_1_6_3')` 正运动学（与官方 `piper_sdk.CalFK(dh_is_offset=0)` 一致至 `< 0.08 mm / 0.001°`）。
  - 经 `JOINT_OFFSET_LM` 跨距离联合优化，得出高精度外参：
    - **平移**：`xyz = [-50.21, +30.97, +62.02] mm`
    - **旋转**：`rpy = [+0.41°, +0.84°, -89.94°]`（精准贴合 `-90°` 机械安装）
    - **一致性 RMS**：旋转 `0.60°`，位置 `5.35 mm`（38 cm 处 `4.55 mm / 0.59°`）
- **硬件零偏诊断发现**：两轮独立数据集交叉验证一致表明，当前这台 PiPER 存在约 **`J3 ≈ -3.22°`、`J5 ≈ +3.40°`** 的机械零点偏移（与断电静置在机械限位时读出 `J3 = +4.24°` 吻合）。普通刚体手眼求解会被该零偏带偏 5° 与 15–50 mm；若后续用松灵官方工具重标硬件机械零点，再重跑一次 `--auto` 标定可将位置一致性 RMS 进一步压至 `1–2 mm`。
- **历史备份**：旧标定自动备份在 `handeye_ws/runtime/backups/`；历史 26 组旧样本保留在 `~/.ros2/easy_handeye2/samples/` 仅供追溯。
- **仿真隔离**：Gazebo 固定使用 [piper_ws/pbvs_sim/sim_mount.calib](../piper_ws/pbvs_sim/sim_mount.calib)，更新实机标定不会影响仿真。

## 2. 工具端 TCP 偏置

- 工具端由 `link6 ← TCP` 定义，目前实机裸法兰测试使用 `--align tcp --tcp-z 0.0`。
- 安装夹爪或标定销钉后，不要直接沿用模型参考值 `0.1358 m`：固定一个空间基准尖点，令销尖以至少 6–8 个不同姿态轻触同一点，记录法兰 `(R_i, p_i)` 并求解最小二乘方程 `R_i · tcp_m + p_i = p_fixed`，核对留出姿态残差后将实测值填入 `--tcp-z`。

## 3. 目标板与相机内参规范

1. **四色板**：`--width-mm`（默认 `114`）与 `--height-mm`（默认 `80`）为红、绿、蓝、黄四个色块**中心间距**（顺时针左上起：红→绿→蓝→黄），不是外框宽度，也不是销径或孔径。若装配圆孔中心相对四色中心存在偏置，须实测并在控制目标中显式补偿。
2. **ArUco 582**：使用 `DICT_ARUCO_ORIGINAL`，`--width-mm / --height-mm` 为黑色外框实测边长（当前 `50 mm`）。
3. **相机内参**：`live_vision.py` 与 `handeye_calib.py` 均直接订阅 D435 实时发布的 `/camera/camera/color/camera_info`（与当前分辨率自动一致），更换相机支架或松动重装后须重新执行手眼标定。
