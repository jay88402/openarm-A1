"""遙操作 follower 側：bridge（自帶 CAN bringup）+ 夾爪節點。

leader 端（openarm_teleop leader_publisher）**刻意不在這裡** —— 它的 main() 是互動選單
（掃描馬達 / 設零點 / 選 7 才開始發布），需要 stdin，launch 起不來。請另開一個終端：

    ros2 run openarm_teleop leader_publisher     # 選 7 開始發布

啟動本 launch：

    ros2 launch openarm_bringup teleop.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gripper = LaunchConfiguration('gripper')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gripper', default_value='true',
            description='是否一併啟動夾爪節點'),

        # leader→follower bridge：訂閱 /arm_command，驅動 CAN 上的 follower 雙臂。
        # CAN bringup（ip link ... bitrate 1000000）由節點自己做，不必事先設。
        Node(
            package='openarm_teleop',
            executable='bridge',
            name='dual_arm_bridge',
            output='screen',
            emulate_tty=True,
        ),

        # 夾爪：訂閱 /gripper_command
        Node(
            package='openarm_teleop',
            executable='gripper_node',
            name='follower_gripper',
            output='screen',
            emulate_tty=True,
            condition=IfCondition(gripper),
        ),
    ])
