# Robot bring-up on the RPi: micro-ROS agent (serial link to the ESP32-S3 board)
# + Foxglove WebSocket bridge, optionally recording an MCAP bag.
#
# Usage (no package build needed, launch the file directly):
#   source /opt/ros/jazzy/setup.bash && source ~/uros_ws/install/setup.bash
#   ros2 launch ~/repo/linorobot2_hardware/launch/bringup.launch.py
#   ros2 launch ... serial_dev:=/dev/ttyUSB1 foxglove_port:=8765 record:=true
#
# Then in Foxglove: Open connection -> Foxglove WebSocket -> ws://<rpi-ip>:8765

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    serial_dev = LaunchConfiguration('serial_dev')
    baudrate = LaunchConfiguration('baudrate')
    foxglove_port = LaunchConfiguration('foxglove_port')
    record = LaunchConfiguration('record')
    bag_dir = LaunchConfiguration('bag_dir')

    return LaunchDescription([
        DeclareLaunchArgument('serial_dev', default_value='/dev/ttyUSB0',
                              description='Serial device of the ESP32-S3 board'),
        DeclareLaunchArgument('baudrate', default_value='921600',
                              description='Must match BAUDRATE in config/config.h'),
        DeclareLaunchArgument('foxglove_port', default_value='8765',
                              description='Foxglove WebSocket port'),
        DeclareLaunchArgument('record', default_value='false',
                              description='Record robot topics to an MCAP bag'),
        DeclareLaunchArgument('bag_dir', default_value=os.path.expanduser('~/bags'),
                              description='Directory for recorded bags'),

        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['serial', '--dev', serial_dev, '-b', baudrate],
            output='screen',
            respawn=True,  # agent exits if the board is unplugged; bring it back
            respawn_delay=2.0,
        ),

        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml'])),
            launch_arguments={'port': foxglove_port}.items(),
        ),

        # ros2 bag creates a timestamped subdirectory (rosbag2_YYYY_MM_DD-...) inside bag_dir
        ExecuteProcess(
            condition=IfCondition(record),
            cmd=['bash', '-c', ['mkdir -p ', bag_dir, ' && cd ', bag_dir,
                                ' && exec ros2 bag record -s mcap'
                                ' /odom/unfiltered /imu/data /battery /sonar /cmd_vel']],
            output='screen',
        ),
    ])
