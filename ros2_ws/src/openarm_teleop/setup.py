from setuptools import find_packages, setup

package_name = 'openarm_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    # GUI 會用檔案路徑啟動同目錄的 bridge.py 等節點，套件必須以一般目錄安裝，不能壓成 zip
    zip_safe=False,
    maintainer='hungyu',
    maintainer_email='doubleradiate@gmail.com',
    description='OpenArm 雙臂遙操作：leader 發布、leader→follower bridge、夾爪節點。',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # 遙操作三件套（README「最短啟動指令」順序）
            'leader_publisher = openarm_teleop.leader_publisher:main',
            'bridge = openarm_teleop.bridge:main',
            'gripper_node = openarm_teleop.gripper_node:main',
            # v2 主控 GUI：硬體連接精靈 + 錄製 + 緊急停止（會自己 spawn 上面三個節點）
            #   ros2 run openarm_teleop openarm_gui --task <任務>
            # ⚠ 與 teleop.launch.py 擇一，不可同時跑（兩份 bridge 會搶同一條 CAN）
            'openarm_gui = openarm_teleop.openarm_gui:main',
            # 工具
            'motor_monitor = openarm_teleop.motor_monitor:main',
            'gripper_set_zero = openarm_teleop.gripper_set_zero:main',
            'setup_u2d2_udev = openarm_teleop.setup_u2d2_udev:main',
            'identify_hardware = openarm_teleop.identify_hardware:main',
            # bridge 除錯 GUI 的離線模擬（不碰硬體）；實機用 `ros2 run openarm_teleop bridge --gui`
            'bridge_gui_demo = openarm_teleop.bridge_gui:main',
        ],
    },
)
