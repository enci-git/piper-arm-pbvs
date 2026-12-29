# 参数与调试手册

[算法和参数对照](architecture.md) 列出了自动仿真、面板、ArUco 影子的不同默认值。实机 alignment 使用配置中的 kp_pos，反向时不自动切到 20。

先在固定输入上比较，再用新目录复跑仿真，最后只在 Shadow 记录候选。一次改变一组相关参数，保留原配置的独立副本、Git HEAD、模型摘要、实际参数、数据源、误差曲线和失败记录。**现场所有运动参数都没有出厂推荐值**。不能把仿真限幅、影子示例或测试夹具抄入现场配置。数字均为代码值或本次软件参考。

## 参数在哪里

- S 为 piper_ws/pbvs_sim，V 为 piper_ws/camera_vision，C 为 piper_ws/src/piper_pbvs_ctrl。
- G 指 scripts/simulation.sh、S/sim_env.sh 和 S/pbvs.py。Shell 环境设置仅对该次运行生效。
- O 指 C/config/shadow.yaml。可在个人目录另存 YAML，用 `ros2 run piper_pbvs_ctrl pbvs_runtime shadow --config "$HOME/shadow-test.yaml" --calibration "$PWD/handeye_ws/calibrations/piper_d435_eih.calib"` 指定。使用前先复制模板到该路径。receive 要使用相同 joint_age、pair_skew 时也传 --config。省略 --config 使用构建时安装的 O。
- H 指 C/config/site.template.yaml 对应的独立 /etc/piper-pbvs/site.yaml，已填控制器名、光学帧和原手眼矩阵，其余字段留待现场验证。控制模式不继承 O 或 C/config/pbvs_params.yaml。运行中不热加载；修改必须停机、撤销原批准、离线验证后重新复核。
- C/config/pbvs_params.yaml 仅给旧轻量模型。enable_control 默认 false，pbvs_sim.launch.py 显式只对轻量模型开启。不要通过修改这个开关授权实物。

### 本机调参检查

在根目录运行 `./scripts/check_runtime.sh --config "$HOME/shadow-test.yaml"` 查看影子参数实际值。重点核对 standoff_m（米）、tcp_m（米）、tcp_rpy（弧度）、hz 和 pbvs。有效性检查通过也不代表可以下发。影子启动时打印所用参数。正式控制只读批准配置，连接前显示控制参数并要求现场确认。可用 `--site-draft piper_ws/runtime/site.draft.yaml` 检查独立草稿；所有 null 需核实，不能用测试夹具、影子配置或模板数值填补现场数据。草稿通过后仍单独检查本机正式配置和持久锁存状态。

## 1. 相机、几何、YOLO、PnP

| 名称和位置 | 单位或示例 | 作用、关系和验证 |
|---|---|---|
| rs_launch.py 的 rgb_camera.color_profile、depth_module.depth_profile、align_depth.enable | 宽×高×Hz，1280×720×15、640×480×15、true | 配对频率受慢流限制。核对分辨率、光学帧、同步率和有效深度 |
| V/vision.py --calibration，JSON width、height、k、d、model | px、畸变系数和模型名 | 此处是内参；分辨率必须一致。固定距离标板检查尺度与边缘残差 |
| --width-mm、--height-mm；H settings.board_mm | mm，按横纵中心距 | 共同决定 PnP 尺度，顺序须一致。历史 114×80。实测标板尺寸后再调整 |
| --confidence；H settings.confidence_gate | 0 到 1，默认 0.25，必须大于零 | 提高通常减少误检也会漏检。固定遮挡、反光、运动样本，比较误检率和有效帧率 |
| V/vision_core.py 的 error 门槛 | 3 px，源码常量 | 四点重投影 RMS。同步门控也拒绝 ≥3。先排除点序、畸变和尺寸问题，不用放宽阈值掩盖翻解 |
| V/vision.py --stale-seconds | s，默认 1.5 | 视觉显示状态超时；实际执行还检查更严格的采集帧龄。--require-depth 在新脚本固定开启 |
| O / H settings.depth_mm | mm，O 为 10 | 板面深度与 PnP 预期深度绝对差上限。6×6 中心采样至少 10 个有效点，孔洞或背景会拒收，先检查实际采样区域 |
| H settings.weights_sha256、intrinsics_sha256 | 64 位小写十六进制 | 对应模型和内参原始字节。与 /vision/quality 同帧核对；场景数据自报摘要不能替代发布者身份认证 |
| O / H settings.frame | 光学帧名 | 必须与 RGB header.frame_id 完全一致，O 为 camera_color_optical_frame |
| pbvs_runtime shadow --calibration；H flange_from_optical | 文件路径；4×4 旋转和平移 m | alignment 校验旧标定哈希并追加光学变换，控制时还须匹配现场矩阵。用固定板多姿态复算，不接受参数回退 |
| O / H settings.tcp_m、tcp_rpy、standoff_m | m、rad、m；O 为 [0,0,0.1358]、[0,0,0]、0.29 | TCP 影响雅可比和悬停误差，先校工具再核验板法向。standoff_m 必须为正 |

硬件视觉入口 PIPER_VISION_PYTHON 允许选择具备 ROS Python 模块和推理库的解释器。导出模型固定为 piper_ws/runtime/vision/best.onnx。核对 `sha256sum piper_ws/runtime/vision/best.onnx piper_ws/camera_vision/config/rgb-1280x720.json`。切换模型先在独立测试前缀验证，无需覆盖原模型。回滚时重新指定上一个内参路径和板参数，移除临时 --confidence，恢复获验收的文件摘要。

## 2. 时间、滤波和预测

| 参数与位置 | 单位和现值 | 作用与检验 |
|---|---|---|
| G PBVS_RENDERER、PBVS_BACKEND | nvidia、cuda | 渲染和推理分开选择。看 servo.log 的 provider、图像率及延迟。可用 system、cpu 对照 |
| G PBVS_TRANSPORT | shm 或 default | 新自动入口首选 panel_transport.xml 的 SHM 和本地 UDP。default 取消该配置。面板始终使用该配置。比较同钟速全采样帧龄 |
| G PBVS_FINE_CLOCK、PBVS_START、PBVS_WIDTH | 固定 1、alignment、640 | 对应 fine_clock.yaml 的 100 Hz、初始关节组、640×480。10 Hz 旧实验另列 |
| G PBVS_LEAD | s，入口 0.022，原 CLI 0.068，可接受 0–0.12 | 叠加实际帧龄。先稳定传输，再看滞后和反向超调；不可用额外提前量补偿长时间断帧 |
| S/target_panel.py LIMIT、ANGLES | ±[400, 300, 350] mm、±[45, 60, 160]° | 输入上限。逆解额外保留 0.08 rad 关节余量，要求第五轴绝对角度至少 0.16 rad，目标与 TCP 高度至少 120 mm |
| S/pbvs.py predict_rotation | 窗口 0.38 s，倾斜预测 0.15 s，盘面预测 0.32 s | 面板模式按观测噪声降低补偿，单分量最多修正 9°。检查停止抖动、反向超调和姿态误差 |
| S/pbvs.py PanelFilter | s、m、°；0.28/0.65 窗口，0.0025/1.5 解锁 | 近 3 帧中位中心和历史锚点，静止时前馈清零，倾角速率低于 3°/s 且中位倾角偏差超过 0.25° 时按 15% 修正锚点，移动用 0.17 s 窗口。最近三帧跨 45–100 ms 且速度偏差超过 0.035 m/s 时，切换到三帧差分和最新位置。用停止峰峰值和 5 mm/s 慢速起步验证 |
| piper_pbvs_ctrl/dynamic.py ReversalPredictor（自动仿真和实机 alignment 共用） | 0.36 s 直线拟合，最多 6 s 历史折返点 | 以视觉观测判别静止、周期和直线运动。首次反向仍有滞后，持续丢失后清除历史。 |
| S/pbvs.py control 与 dynamic.py bounded_velocity（自动仿真） | 位置增益 11，姿态权重 0.105，反向时短时切换到 20 和 0.025 | 反向优先跟随位置，需同时检查姿态误差。用 constant 和 accept 分别检查往返与正弦误差。 |
| S/pbvs.py command_twist（面板） | 姿态权重 0.26，阻尼 0.003，关节限速 1.1 rad/s，加速度上限 4 rad/s² | 每个控制周期在各轴速度和加速度约束内求解有界最小二乘。用 range 对比随机轨迹位置及圆形轨迹姿态 P95。 |
| tracking.py fit_motion、observe | 0.38 s、姿态时间常数 0.15/0.6 s | 普通轨迹优先使用周期拟合。检查突然反向、慢移重启和误差尾部。属于源码常量，不是 ROS 参数 |
| O / H settings.hz | Hz，O 为 50 | 参考周期为倒数，和心跳、图像帧龄一起检查。控制频率不代表相机频率 |
| O / H settings.image_age、joint_age、pair_skew | s，O 为 0.15、0.15、0.03 | 图像最大帧龄不得超过 0.15；关节年龄覆盖三组；组间最大时差不大于关节年龄。控制也以 pair_skew 检查时基漂移。注入延迟、重放和冻结 |
| O / H pbvs.ff_gain、max_target_vel_est | 比例、m/s，O 为 1、0.135 | 速度前馈权重与限幅 |
| O / H pbvs.lead_s | s，O 为 0.022 | 在图像帧龄基础上附加，范围 0–0.05 |

回滚时使用无环境覆盖的新终端，以 O 的原始文件重测。滤波常量只能通过经过回归的版本切换，不要将虚构的同名键写入 YAML。

## 3. PBVS 与执行限制

O 对应顶层字段，H 对应 settings 下的同名字段。

| 参数 | 单位和影子示例 | 相互作用及验证 |
|---|---|---|
| pbvs.kp_pos | s⁻¹，7 | 位置误差比例增益 |
| pbvs.kp_rot | s⁻¹，3 | 姿态误差比例增益 |
| pbvs.max_lin_vel、max_ang_vel | m/s、rad/s，0.06、0.35 | 末端参考限幅。0.06 无法保证跟上 0.1 m/s 目标，不得因此直接放宽现场限制 |
| H settings.pbvs.max_lin_acc、max_ang_acc | m/s²、rad/s² | 限制末端参考速度变化。影子沿用代码 1.8 和 5.0，不代表实物允许值 |
| joint_scale | 比例，O 为 0.18 | 乘以运动学模型关节速度上限，取值 (0,1]。独立于驱动速度百分比 |
| H speed_percent、limits.percent_cap | 整数 % | 显式 MOVE J 全局倍率和许可上限，1–100 且前者不超过后者。缺失、零、浮点及超限均拒绝 |
| H limits.lower、upper | rad，按 joint1…6 各六项 | 实测、原始和量化目标均须在区间，区间不得突破模型极限 |
| H limits.velocity、acceleration、jerk | rad/s、rad/s²、rad/s³，六轴共用标量 | 对量化参考按相邻周期求一至三阶差分，实测另检查超速。检查峰值和采样抖动；不能推断真实加速度和加加速度已受控 |
| H limits.step、following | rad | 单次参考变化、相对实测变化和跟踪偏差。检查启动、突变、饱和与迟滞 |
| H limits.xyz_min、xyz_max | m，基座 XYZ 三项 | 允许 TCP 工作箱。实测、期望和插值路径一并检查，不能替代碰撞检测 |
| H limits.target_jump、rotation_jump | m、rad | 相邻期望工具位姿平移和转角门限。用平面翻解、跳点及正常最快目标回放对照 |
| H limits.command_age、heartbeat | s | 指令最长年龄不大于心跳，心跳需大于周期。模拟暂停、崩溃和积压，不允许恢复后自动继续 |
| H limits.still_speed、still_time、stop_timeout | rad/s、s、s | 停稳速度小于 velocity，要求连续满足时间小于确认超时；用新鲜实测数据及现场独立测量验证 |
| H channel、serial、firmware | 接口名、标识字符串 | 通道及人工核对信息，序列号与固件不会自动读取 |

顺序为几何、传输、静止、反馈、速度、加速度、加加速度、前馈、预测。先用固定历史样本和影子记录检查量化后差分、误差与停止距离预算。保护拒绝一律按故障处理，不能靠放宽上限消除报错。每项只改变一个变量；保留未调整的对照。回退现场策略必须停机、恢复先前经独立复核且仍适用的配置、重新核对和人工复位。没有合格现场参数时回到禁用状态。

## 4. 实机实用追踪参数（start_live_track.sh / live_*）

[start_live_track.sh](../scripts/start_live_track.sh) 为已通过实机动态追踪验证的轻量实机栈，参数独立于 `shadow.yaml` 与 `site.yaml`，均通过命令行显式指定。

| 参数 / 项 | 默认 / 实机验证值 | 说明与调优经验 |
|---|---|---|
| 视觉采集分辨率与帧率 | `640×480 @ 60 Hz` 纯 RGB（默认不启深度） | 避免 D435 开启对齐深度时 USB 带宽/流启动异常导致掉至 ~5 Hz；仅在需要深度校验时传 `--with-depth` |
| 四色板推理后端 | 自动优先 `piper_ws/pbvs_sim/runtime/ort-gpu` (CUDA) → OpenVINO → CPU | RTX 3060 CUDA 单帧约 5 ms，实测满 59.5–59.9 Hz；CPU/OpenVINO 会引入卡顿 |
| 四色板防误检 | Top-6 NMS 候选 + 严格四色 R/G/B/Y HSV 质心 + 中心暗色背景检验 | 消除办公椅等深色背景误锁；配合 `--show` 实时确认绿框与四色圆点 |
| `--align` 与 `--tcp-z` | `--align tcp --tcp-z 0.0`（裸法兰）；装夹爪/销钉按实测填写（模型参考 `0.1358`） | `tcp` 对准末端工具/法兰，`camera` 对准相机光心 |
| `--standoff` | 四色板 `0.40 m`，ArUco 582 `0.29 m` | 四色板过远（如 0.58 m）时小色块面积减小易影响识别稳定性，过近时大倾角易出视野，0.40 m 兼顾视野与清晰度 |
| `--controller` | `decoupled`（默认），可选 `smooth` / `dynamic` | `decoupled` 使用无杠杆解耦控制，抑制 PnP 倾角抖动经悬停距离放大造成的平移晃动；`dynamic` 接入共享 `Alignment` |
| `--speed-profile` | `slow` / `dynamic` | `dynamic` 档下采用位置优先加权有界最小二乘（权重 `[1,1,1,0.11,0.11,0.11]`、`max_v = 0.22 m/s`、`max_lin_acc = 1.1 m/s²`、`max_ddq = 6.5·dt`），解决目标向下移动时 J3 加速度受限导致的跟随滞后 |
| 丢目标策略与回就绪位 | 丢目标平滑减速原地 `HOLD`；`./scripts/go_ready.sh` 回 `[0, 1.0, -0.95, 0, 0.65, 0]` | 目标重现后自动平滑恢复跟踪；已使能且在 `CAN_CTRL` 下重连时自动跳过 `MotionCtrl_1` 防止掉臂 |
