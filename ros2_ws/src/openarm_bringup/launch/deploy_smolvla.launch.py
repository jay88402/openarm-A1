"""SmolVLA 部署（手臂機側）：bridge + 夾爪 + ZMQ client。

policy server 不需要 ROS，先起好（單機就在本容器內，跨機則在 GPU 機）：

    ros2 run openarm_server smolvla_policy_server --ckpt <ckpt> --port 5555 --device cuda

然後（手臂機）：

    ros2 launch openarm_bringup deploy_smolvla.launch.py \\
        server:=192.168.0.10:5555 task:="pick up the yarn" execute:=true

預設 execute:=false（只推論不送命令），確認動作合理後再開 true。
pickplace:=true 改用 pick/place 兩段式 console client（語言指令由選單從 TASKS 選，
不吃 task:= 參數）。

pickplace_action:=true 改用 pick/place action server（一個 goal = 一段），語言指令由
goal 的 task_key 查 TASKS：

    ros2 launch openarm_bringup deploy_smolvla.launch.py \\
        server:=192.168.0.10:5555 pickplace_action:=true execute:=true
    ros2 action send_goal /pickplace_segment \\
        openarm_interfaces/action/PickPlaceSegment \\
        "{task_key: yarn, segment: 1, execute: true}" --feedback
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _client_node(context, *args, **kwargs):
    """在 launch 期組 argv：--execute / --right-only 是 store_true，
    得在這裡決定「帶或不帶」，不能用 substitution 硬拼（空字串會被 argparse 當位置參數）。

    action 版是純 ROS2 節點（吃 --ros-args 參數而非 argparse），所以另走一條分支。"""
    if _is_true(context, 'pickplace_action'):
        return [Node(
            package='openarm_deploy', executable='pickplace_action_server',
            name='pickplace_action_server', output='screen', emulate_tty=True,
            parameters=[{
                'server': LaunchConfiguration('server').perform(context),
                'execute': _is_true(context, 'execute'),
                'monitor': _is_true(context, 'monitor'),
            }],
        )]

    pickplace = _is_true(context, 'pickplace')

    argv = ['--server', LaunchConfiguration('server').perform(context)]
    if not pickplace:
        # pickplace client 的語言指令走選單（讀 openarm_data 的 TASKS），沒有 --task；
        # 它也天生就是右臂 8 維，沒有 --right-only 這個旗標（給了會 argparse 報錯）。
        argv += ['--task', LaunchConfiguration('task').perform(context)]
        if _is_true(context, 'right_only'):
            argv.append('--right-only')
    if _is_true(context, 'execute'):
        argv.append('--execute')
    if _is_true(context, 'monitor'):
        argv.append('--monitor')

    executable = 'smolvla_pickplace_client' if pickplace else 'smolvla_client'
    return [Node(
        package='openarm_deploy',
        executable=executable,
        name=executable,
        output='screen',
        emulate_tty=True,
        arguments=argv,
    )]


def generate_launch_description():
    arms = LaunchConfiguration('arms')

    return LaunchDescription([
        DeclareLaunchArgument('server', description='ZMQ policy server host:port'),
        DeclareLaunchArgument(
            'task', default_value='',
            description='語言指令（要與訓練資料一字不差）；pickplace:=true 時不用'),
        DeclareLaunchArgument(
            'execute', default_value='false',
            description='true 才真的送關節命令；false 只推論不動手臂'),
        DeclareLaunchArgument(
            'right_only', default_value='true',
            description='右臂-only 8 維主線模型用 true'),
        DeclareLaunchArgument(
            'pickplace', default_value='false',
            description='true 用 pick/place 兩段式 console client（手動除錯用）'),
        DeclareLaunchArgument(
            'pickplace_action', default_value='false',
            description='true 用 pick/place action server（一個 goal = 一段）；'
                        '優先於 pickplace，不吃 task:= 參數'),
        DeclareLaunchArgument(
            'monitor', default_value='false',
            description='開 tkinter 視窗即時預覽相機'),
        DeclareLaunchArgument(
            'arms', default_value='true',
            description='是否一併啟動 bridge + 夾爪（已在別的終端跑就設 false）'),

        Node(
            package='openarm_teleop', executable='bridge',
            name='dual_arm_bridge', output='screen', emulate_tty=True,
            condition=IfCondition(arms),
        ),
        Node(
            package='openarm_teleop', executable='gripper_node',
            name='follower_gripper', output='screen', emulate_tty=True,
            condition=IfCondition(arms),
        ),

        OpaqueFunction(function=_client_node),
    ])
