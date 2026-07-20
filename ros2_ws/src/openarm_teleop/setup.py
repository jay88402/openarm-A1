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
    zip_safe=True,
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
            # 工具
            'motor_monitor = openarm_teleop.motor_monitor:main',
            'gripper_set_zero = openarm_teleop.gripper_set_zero:main',
            'setup_u2d2_udev = openarm_teleop.setup_u2d2_udev:main',
        ],
    },
)
