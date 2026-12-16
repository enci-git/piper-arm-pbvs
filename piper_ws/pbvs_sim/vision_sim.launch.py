import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

from scene import generate


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    generate(directory)
    robot = (directory / "piper_camera.urdf").read_text()
    clock_args = []
    if os.getenv("PBVS_FINE_CLOCK") == "1":
        clock_args = ["--ros-args", "--params-file", str(directory / "fine_clock.yaml"), "--"]
    if os.getenv("PBVS_PANEL") == "1":
        clock_args = ["--lockstep", *clock_args]
    server = ExecuteProcess(
        cmd=["gzserver", "--verbose", "-s", "libgazebo_ros_init.so", "-s",
             "libgazebo_ros_factory.so", str(directory / "target.world"), *clock_args], output="screen")
    publisher = Node(package="robot_state_publisher", executable="robot_state_publisher",
                     parameters=[{"use_sim_time": True, "robot_description": robot,
                                  "publish_frequency": 50.0}], output="screen")
    spawn = Node(package="gazebo_ros", executable="spawn_entity.py",
                 arguments=["-entity", "piper", "-topic", "robot_description"], output="screen")
    controllers = Node(package="controller_manager", executable="spawner",
                       arguments=["joint_state_broadcaster", "arm_controller",
                                  "--controller-manager-timeout", "45"], output="screen")
    def on_spawn_exit(event, context):
        if event.returncode == 0:
            return [controllers]
        return [EmitEvent(event=Shutdown(reason="PiPER spawn failed"))]

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=on_spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=server, on_exit=[
            EmitEvent(event=Shutdown(reason="Gazebo server exited"))])),
        server, publisher, spawn,
    ])
