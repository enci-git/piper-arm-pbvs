import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('piper_description'),
        'urdf',
        'piper_description.urdf',
    )
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_desc = f.read()

    return LaunchDescription([
        # Publish full URDF TF tree (base_link -> ... -> link6) from live /pbvs/measured/joints
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='piper_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            remappings=[('joint_states', '/pbvs/measured/joints')],
            output='screen',
        ),
        # Alias link6 -> flange so handeye_calibrate.py can lookup base_link -> flange
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='link6_to_flange_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'link6', 'flange'],
            output='screen',
        ),
    ])
