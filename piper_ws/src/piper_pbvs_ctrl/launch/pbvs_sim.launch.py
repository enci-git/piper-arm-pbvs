import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('piper_pbvs_ctrl'),
        'config',
        'pbvs_params.yaml',
    )
    return LaunchDescription([
        Node(
            package='piper_pbvs_ctrl',
            executable='sim_plant_node',
            name='piper_sim_plant_node',
            output='screen',
        ),
        Node(
            package='piper_pbvs_ctrl',
            executable='pbvs_node',
            name='piper_pbvs_node',
            parameters=[cfg, {'enable_control': True}],
            output='screen',
        ),
    ])
