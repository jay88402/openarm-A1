from setuptools import find_packages, setup

package_name = 'openarm_server'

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
    description='SmolVLA / pi0.5 ZMQ 推論 server + pi0.5 LoRA 就地 merge（非 ROS 節點，只借 ros2 run 當啟動器）。',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # 不是 ROS 節點：entry point 只是 setuptools console_script，
            # ros2 run 找得到就能跑，與 rclpy 無關。
            # 兩個名字是同一支 server（policy 類型讀 ckpt config），只差預設 port。
            'smolvla_policy_server = openarm_server.policy_server:main',
            'pi05_policy_server = openarm_server.policy_server:main_pi05',
            # 部署機就地 merge pi0.5 LoRA adapter（同樣不是 ROS 節點，需要 peft）
            'pi05_merge_on_device = openarm_server.pi05_merge_on_device:main',
        ],
    },
)
