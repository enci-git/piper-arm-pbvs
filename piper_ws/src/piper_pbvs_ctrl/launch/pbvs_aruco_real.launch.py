import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    raise RuntimeError("Legacy hardware launch retired. See docs/hardware_guide.md")


def archived_description():
    cfg = os.path.join(
        get_package_share_directory('piper_pbvs_ctrl'),
        'config',
        'pbvs_params.yaml',
    )

    calib_arg = DeclareLaunchArgument(
        'handeye_calibration_file',
        default_value=os.path.expanduser('~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib'),
        description='Path to easy_handeye2 .calib or calibration_candidates.json',
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera/camera/color/image_raw',
        description='RGB image topic',
    )
    info_topic_arg = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera/color/camera_info',
        description='Camera info topic',
    )
    marker_size_arg = DeclareLaunchArgument(
        'marker_size_m',
        default_value='0.05',
        description='Measured black square side length of ArUco marker in meters',
    )
    target_id_arg = DeclareLaunchArgument(
        'target_id',
        default_value='582',
        description='ArUco marker ID to track',
    )
    standoff_arg = DeclareLaunchArgument(
        'standoff_z_m',
        default_value='0.16',
        description='Safe hover standoff distance in front of the ArUco marker (meters)',
    )
    align_cam_arg = DeclareLaunchArgument(
        'align_camera_center',
        default_value='true',
        description='If true, center marker in camera optical center; if false, align gripper/pin tip',
    )
    enable_ctrl_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='false',
        description='Set true to actually send /joint_states commands to the real arm',
    )

    return LaunchDescription([
        calib_arg,
        image_topic_arg,
        info_topic_arg,
        marker_size_arg,
        target_id_arg,
        standoff_arg,
        align_cam_arg,
        enable_ctrl_arg,
        Node(
            package='piper_pbvs_ctrl',
            executable='aruco_target_node',
            name='aruco_target_node',
            parameters=[{
                'image_topic': LaunchConfiguration('image_topic'),
                'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                'aruco_dict': 'DICT_ARUCO_ORIGINAL',
                'target_id': LaunchConfiguration('target_id'),
                'marker_size_m': LaunchConfiguration('marker_size_m'),
            }],
            output='screen',
        ),
        Node(
            package='piper_pbvs_ctrl',
            executable='pbvs_node',
            name='piper_pbvs_node',
            parameters=[
                cfg,
                {
                    'joint_cmd_topic': '/joint_states',
                    'handeye_calibration_file': LaunchConfiguration('handeye_calibration_file'),
                    'enable_control': LaunchConfiguration('enable_control'),
                    'align_camera_center': LaunchConfiguration('align_camera_center'),
                    # Hover standoff_z_m in front of marker (+Z) with camera/tool +Z facing marker (-Z)
                    'hole_standoff_z_m': LaunchConfiguration('standoff_z_m'),
                    'hole_standoff_rpy_rad': [3.14159265, 0.0, 0.0],
                    # Responsive 50 Hz 6-DOF translation + rotation tracking with anti-jitter
                    'control_rate_hz': 50.0,
                    'max_joint_vel_scale': 0.35,
                    'max_lin_vel': 0.18,
                    'max_ang_vel': 0.85,
                    'kp_pos_far': 2.2,
                    'kp_pos_near': 1.2,
                    'kp_rot_far': 2.4,
                    'kp_rot_near': 1.3,
                },
            ],
            output='screen',
        ),
    ])
