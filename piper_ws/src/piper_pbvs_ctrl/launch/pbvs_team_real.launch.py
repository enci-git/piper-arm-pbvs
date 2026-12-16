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
    hole_topic_arg = DeclareLaunchArgument(
        'hole_pose_topic',
        default_value='/vision/target_pose_camera',
        description='Target PoseStamped topic in camera_color_optical_frame',
    )
    joint_state_arg = DeclareLaunchArgument(
        'joint_state_topic',
        default_value='/joint_states_single',
        description='Live joint state topic (/joint_states_single for piper driver, /handeye/joint_states for read-only feedback)',
    )
    standoff_arg = DeclareLaunchArgument(
        'standoff_z_m',
        default_value='0.15',
        description='Safe hover standoff distance in front of target (meters)',
    )
    enable_ctrl_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='false',
        description='Set true to actually send /joint_states commands to the real arm',
    )

    return LaunchDescription([
        calib_arg,
        hole_topic_arg,
        joint_state_arg,
        standoff_arg,
        enable_ctrl_arg,
        Node(
            package='piper_pbvs_ctrl',
            executable='pbvs_node',
            name='piper_pbvs_node',
            parameters=[
                cfg,
                {
                    'joint_state_topic': LaunchConfiguration('joint_state_topic'),
                    'joint_cmd_topic': '/joint_states',
                    'hole_pose_topic': LaunchConfiguration('hole_pose_topic'),
                    'handeye_calibration_file': LaunchConfiguration('handeye_calibration_file'),
                    'enable_control': LaunchConfiguration('enable_control'),
                    'hole_standoff_z_m': LaunchConfiguration('standoff_z_m'),
                    'hole_standoff_rpy_rad': [3.14159265, 0.0, 0.0],
                    # Conservative safe limits for real-robot testing
                    'max_joint_vel_scale': 0.18,
                    'max_lin_vel': 0.06,
                    'max_ang_vel': 0.35,
                    'kp_pos_far': 1.5,
                    'kp_pos_near': 1.0,
                    'kp_rot_far': 1.5,
                    'kp_rot_near': 1.0,
                },
            ],
            output='screen',
        ),
    ])
