历史组件说明：旧主目录路径及历史实验描述仅供参考，以仓库根目录README为准。

真实 D435 视觉前端
独立于机械臂仿真，不发布机械臂指令。
相机 ROS 域为 0，640x480 RGB + 对齐深度 15 FPS。
./run_vision.sh --seconds 60
提供色块中心间距后才能运行米制 PnP：
./run_vision.sh --width-mm 实测水平中心距 --height-mm 实测竖直中心距 --seconds 60
输出话题 /vision/target_pose_camera 和 /vision/target_valid。
记录位于 records/时间目录，包含 measurements.csv、calibration.json、latest.png、summary.json。
PnP 重投影误差不是独立三维精度证明。手机显示尺寸需要实际测量。
真实靶标颜色阈值已适配当前画面，仍需采集真实数据提升泛化与检出稳定性。

2026-11-23 用户棋盘格标定参数已保存 config/rgb-1280x720.json。
RGB 固定1280x720，程序拒绝其他图像尺寸。PnP使用用户标定，驱动原始内参也记录供比较。
启动相机：./start_camera.sh（已有相机节点运行时沿用已有节点）。
四色模式：./run_vision.sh --width-mm 实测横向中心距 --height-mm 实测竖向中心距
棋盘模式：./run_vision.sh --board 横向内角点数 竖向内角点数 --square-mm 实测单格边长
棋盘坐标原点在内角点阵中心，X沿列、Y沿行，Z为右手系。
棋盘近似对称，角点顺序可能翻转，正式姿态跟踪需增加非对称方向标记或采用ChArUco。
PnP 轴线与XYZ叠加在records中latest.png。彩色图保持原始畸变，PnP使用K和D处理。
深度比较使用对齐深度的原始对应像素，深度值与PnP差异仅作辅助检查。
用户标定RMS 0.920017px未作独立标定图像复核。
棋盘已配置为11x8内角点，15mm单格。运行 ./run_chessboard.sh --seconds 120。
rqt_image_view选择 /vision/annotated_image 可看88角点、坐标轴和XYZ。
2026-11-23测试 records/20261123-200609，15/15处理帧有效。
棋盘模式使用传统角点检测和PnP；YOLO四色模式另保留。

Correction: user measured square side is 20 mm. run_chessboard.sh updated. Earlier 15 mm measurements have incorrect metric scale and remain historical records.

2026-11-26 深度同步修复
./record_static.sh 60 同时记录原始rosbag和同步棋盘PnP数据。
日志新增depth_status、sync_dt_ms、pnp_depth_at_sample_m、depth_minus_pnp_mm和四元数。
分析见 analysis/verification-report.txt 与 historical-summary.csv。
需要整板入镜；棋盘尺度20mm，内角点11x8。
原始记录没有精确尺测标签，绝对精度评价需补采。

2026-11-26 可回放视觉前端更新
vision.py 负责ROS收发/CSV/标注图；vision_core.py负责棋盘角点、PnP、深度和有效状态。
默认RGB内参仍使用用户1280x720标定，棋盘单格20mm、11x8内角点。
图像订阅根据发布端QoS使用可靠传输，队列10；D435已对齐RGB/深度使用精确时间戳。
OpenCV限制为1线程，半分辨率找角点后原分辨率亚像素细化。
/vision/target_state 为LOST、REACQUIRING、TRACKING；
/vision/target_valid仅TRACKING为true。默认1.5秒没有有效更新即失效。
连续两帧确认才发布 /vision/target_pose_camera；/vision/quality为JSON质量诊断。
棋盘对称导致的180度排序反转按前帧角点消歧，但首次绝对朝向仍有歧义。

实时：./run_chessboard.sh --seconds 120
严格同步静态录制：./record_static.sh 60
动态录制：./record_dynamic.sh 90
动态模式按最新RGB持续估计位姿，深度在匹配时才参与比较，不用低频深度阻塞RGB。
相机先在另一终端运行 ./start_camera.sh。
rqt_image_view选择 /vision/annotated_image。

离线重算全部配对帧：
./run_chessboard.sh --bag bags/static-20261126-170335 --label 自定义新名称
受控黑屏（原始图像不改动）：
./run_chessboard.sh --bag bags/static-20261126-170335 --mask 15 20 --label 自定义新名称
正常ROS入口回放（ROS域81，和实机域0隔离）：
./replay_live.sh bags/static-20261126-170335 自定义新名称 1
已有label目录不会覆盖。

离线验证六段共449对有效RGB/深度。结果analysis/verified。
输入记录全部静态。人工黑屏回放仅验证状态逻辑，不等于真实运动/遮挡实验。
50cm与35cm距离偏差仍需独立复核。深度与PnP差值约-3.3至-6.5mm，
未拟合固定补偿，保留驱动内参PnP诊断供比较。

真实动态测试结果
主包bags/dynamic-20261126-180322，在线记录records/20261126-180325。
补充包bags/dynamic-20261126-175809。
逐RGB审核：
./run_chessboard.sh --bag bags/dynamic-20261126-180322 --all-rgb --label 新审核名称
原始包不改动，--all-rgb逐帧处理，匹配到深度时附带对照。
分析结果在analysis/dynamic-verified/report.txt及dynamic-result.png。
由于旧相机缓存，包开头各有2张过期图像，审核统计中按录制接收时刻与头时间戳相差>1秒排除。

工作空间统一运行说明现位于 /home/fec/piper_ws/README.txt。2026-11-28清理了历史日志、缓存和过渡输出，详见camera_vision/analysis/cleanup-20261128.json。
