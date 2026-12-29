"""遙操作 follower 側：bridge（自帶 CAN bringup）+ 夾爪節點。

leader 端（openarm_teleop leader_publisher）**刻意不在這裡** —— 它的 main() 是互動選單
（掃描馬達 / 設零點 / 選 7 才開始發布），需要 stdin，launch 起不來。請另開一個終端：

    ros2 run openarm_teleop leader_publisher     # 選 7 開始發布

啟動本 launch：

    ros2 launch openarm_bringup teleop.launch.py

────────────────────────────────────────────────────────────────────────────
⚠ 與 openarm_gui.py 功能重疊 —— 兩者擇一，不可同時使用
────────────────────────────────────────────────────────────────────────────
openarm_gui.py 會自己 spawn bridge + gripper_node（還多了 leader 的 headless
模式、硬體連接精靈、緊急停止、對位閘門）。本 launch 也會起 bridge + gripper_node。

同時跑的後果：兩份 bridge 同時對同一條 CAN 送 MIT 指令，兩組目標值互相覆蓋，
手臂行為完全無法預測。這不是「比較慢」，是會動得很怪而且查不出原因。

選哪個：
  * 要錄資料、要安全閘門與緊急停止 → openarm_gui.py
  * 只想快速把 follower 帶起來做單點測試，不需要 GUI → 本 launch

本 launch 起的 bridge 不帶 --gui，也收不到 /estop 以外的 GUI 控制；
緊急停止仍可用（bridge 有訂閱 latched 的 /estop），但沒有人會去發它。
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
