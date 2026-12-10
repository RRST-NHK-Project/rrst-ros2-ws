# ak_gamepad.launch.py
# joy_node と ak_gamepad_node を、config/ak_params.yaml を読み込んで一度に起動する。
#
#   ros2 launch AKmode ak_gamepad.launch.py
#   ros2 launch AKmode ak_gamepad.launch.py params_file:=/path/to/my_params.yaml
#   ros2 launch AKmode ak_gamepad.launch.py use_joy:=false     # joy_node を別で起動している場合
#
# ros2can (serial_tx_<ID> / serial_rx_<ID> を橋渡しするノード) は含めていないので、
# いつもの方法で別に起動してください。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('AKmode'), 'config', 'ak_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='ak_gamepad_node のパラメータファイル (YAML)'),
        DeclareLaunchArgument(
            'use_joy', default_value='true',
            description='joy_node も一緒に起動する (false で起動しない)'),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            condition=IfCondition(LaunchConfiguration('use_joy')),
        ),
        Node(
            package='AKmode',
            executable='ak_gamepad_node',
            name='ak_gamepad_node',     # YAML の先頭キーと一致させる
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
