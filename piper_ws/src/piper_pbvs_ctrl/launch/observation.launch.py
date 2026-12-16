from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('readonly','shadow'):
        raise ValueError('Only non-actuating modes can be launched')
    args = [mode]
    if mode == 'shadow':
        path = LaunchConfiguration('calibration').perform(context)
        if not path:
            raise ValueError('Provide calibration:=/absolute/path')
        args += ['--calibration', path]
    return [Node(package='piper_pbvs_ctrl', executable='pbvs_runtime',
                 arguments=args, output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode', default_value='readonly'),
                              DeclareLaunchArgument('calibration', default_value='~/.ros2/easy_handeye2/calibrations/piper_d435_eih.calib'),
                              OpaqueFunction(function=nodes)])
