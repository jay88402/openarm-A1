from setuptools import find_packages, setup

package_name = 'openarm_deploy'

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
    description='OpenArm VLA 部署端 ROS2 client（SmolVLA / pi0.5，ZMQ）。',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # SmolVLA / pi0.5 共用同一支 ZMQ client（換 port：5555 / 5556）
            'smolvla_client = openarm_deploy.smolvla_client:main',
            'smolvla_pickplace_client = openarm_deploy.smolvla_pickplace_client:main',
            # 分段取放的 ROS2 action 版（一個 goal = 一段），與上面那支共用 pickplace_core
            'pickplace_action_server = openarm_deploy.pickplace_action_server:main',
        ],
    },
)
