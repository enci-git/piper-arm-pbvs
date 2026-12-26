# PiPER 实机准备清单

本机工作副本为 `piper_ws/runtime/site.draft.yaml`，不随 Git 发布。该草稿不含运动许可。现有控制程序不自动使能。现场验收按 [教程第 4 节](../TUTORIAL.md#robot) 和 [安全说明](safety.md) 执行。

## 先核对标靶

[影子入口](../scripts/start_shadow.sh) 默认使用 ArUco 582（50 mm），四色板用 `--profile color`。正式控制单独读取 `/etc/piper-pbvs/site.yaml`，不会继承影子选择。核对实际标靶、尺寸、识别模式和配置中的校验信息。见[系统架构](architecture.md)。

## 已从文件核对或预填

- `calibration_sha256`、`flange_from_optical` 来自本机与工作区内容一致的 PARK 标定，已是 link6 ← 彩色光学系。
- `settings.weights_sha256` 和 `settings.intrinsics_sha256` 对应运行时 best.onnx 与 rgb-1280x720.json。10 份现场记录中 9 份内参相同，另 1 份使用不同内参。仍需核实相机身份及实际选用的文件。
- 四色板中心距 114 × 80 mm 来自历史记录，现场复尺。置信度 0.25 取自视觉入口默认值。核对 `/vision/quality` 同帧的尺寸、摘要、置信度和光学帧。
- alignment 规划器，计划频率 50 Hz，板局部负 Z 方向悬停 0.29 m。频率是调度目标，不代表实测频率。核实安装、实际工具和工作空间后再验收。

## 初次安装

以实际运行控制程序的普通账号在本机终端执行。首次安装需要管理员权限。脚本不会打开设备、使能、发送指令、写入批准摘要或删除锁存。

```bash
cd /home/fec/piper-vision-servo
./scripts/prepare_site.sh
./scripts/check_runtime.sh --site-draft piper_ws/runtime/site.draft.yaml
```

第一条脚本创建 root 所有的 /etc/piper-pbvs 和 site.yaml，并为运行账号准备 /var/lib/piper-pbvs。已有配置、批准摘要或锁存时停止，保留原文件。可先执行 `./scripts/prepare_site.sh --preview`，仅在临时目录演练。安装后修改本地草稿不会自动更新系统配置。正式文件须经现场人员复核并独立登记批准摘要。在此之前预检失败符合预期。

## 待填字段（共 38 项）

### 需要连接设备或现场实测的数据

| 采集环节 | 字段 | 核对内容 |
|---|---|---|
| 设备与总线 | channel、firmware | 核对实际 CAN 映射与当前固件，不能仅凭接口名猜测 |
| 工具几何 | settings.tcp_m、settings.tcp_rpy | 实际夹持状态下的工具中心及轴向，米与弧度，模型 135.8 mm 不能代替测量 |
| 视觉和反馈 | settings.image_age、settings.joint_age、settings.pair_skew、settings.depth_mm | 曝光帧龄、反馈间隔、三组关节时间偏差、深度与 PnP 残差。由记录和现场约束共同确定阈值 |
| 时间与跟踪 | settings.pbvs.lead_s、limits.command_age、limits.heartbeat、limits.following | 实测延迟、时间抖动和跟踪偏差，核实故障响应 |
| 停止与停稳 | limits.still_speed、limits.still_time、limits.stop_timeout | 需现场验证停稳识别及停止表现，程序不会自行测出允许值 |

### 可从现场资料、台架或独立审批确定的项目

以下项目不一定需要通电读取，不能从当前仓库直接确定。控制参数可先用离线数据评估，最终由现场复核。没有独立验收依据时不填运动值。

| 来源 | 字段 |
|---|---|
| 铭牌、资产记录及授权期限 | serial、expires_unix |
| 机械限制、工装、负载及实际工作范围 | limits.lower、limits.upper、limits.xyz_min、limits.xyz_max |
| 驱动及关节运动限制 | speed_percent、settings.joint_scale、limits.percent_cap、limits.velocity、limits.acceleration、limits.jerk、limits.step |
| 工具运动与控制器调参 | settings.pbvs 下的 kp_pos、kp_rot、max_lin_vel、max_ang_vel、max_lin_acc、max_ang_acc、ff_gain、max_target_vel_est |
| 真实目标轨迹及异常跳变记录 | limits.target_jump、limits.rotation_jump |

字段单位及约束见[参数手册](parameter_tuning.md)。不以测试夹具或影子参数代替现场限值。待填字段、现场配置和锁存状态分别检查；即使草稿通过也不授权运动。
