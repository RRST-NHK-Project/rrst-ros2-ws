from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# BR独ステ4輪(2026-12-24〜): 駆動ノードを4つ(独ステ1〜4 = DEVICE_ID 201・207・208・209)起動する。
# 設定は config/damiao_br4.yaml(各ノードの名前 damiao_driver_u1〜u4 の欄)。
# PC<->ESP32の通信は ros2can を別ターミナルで起動して使う(HOSTの1本のUSBで4つのDEVICE_IDを扱う):
#   ros2 run ros2can ros2can --nogui


def generate_launch_description():
    use_joy = LaunchConfiguration('use_joy')
    config_file = LaunchConfiguration('config')

    drivers = [
        Node(
            package='damiao_ctrl',
            executable='damiao_driver_node',
            name=f'damiao_driver_u{k}',
            output='screen',
            parameters=[config_file],
        )
        for k in (1, 2, 3, 4)
    ]

    return LaunchDescription([
        # 同じPC内だけで通信する(damiao_ctrl.launch.pyと同じ理由。ros2canも同じ設定で起動すること)
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument(
            'use_joy', default_value='false',
            description='PS4コントローラのテレオペ(joy_node + ps4_teleop_node)を起動するか'),
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('damiao_ctrl'), 'config', 'damiao_br4.yaml']),
            description='読み込む設定ファイル(段階速度テストは config/damiao_br4_step_test.yaml)'),
        *drivers,
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            # ps4_teleop_nodeは/joyの送り直し(autorepeat)を生存確認に使うので0にしないこと
            parameters=[{'autorepeat_rate': 20.0, 'deadzone': 0.05}],
            condition=IfCondition(use_joy),
        ),
        Node(
            package='damiao_ctrl',
            executable='ps4_teleop_node',
            name='ps4_teleop_node',
            output='screen',
            parameters=[config_file],
            condition=IfCondition(use_joy),
        ),
    ])
