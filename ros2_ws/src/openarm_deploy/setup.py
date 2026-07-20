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
    description='OpenArm VLA 部署端 ROS2 client（SmolVLA / pi0.5 / openpi）。',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # 主線：SmolVLA over ZMQ
            'smolvla_client = openarm_deploy.smolvla_client:main',
            'smolvla_pickplace_client = openarm_deploy.smolvla_pickplace_client:main',
            # 其他傳輸層 / 單機 in-process 測試
            'smolvla_grpc_client = openarm_deploy.smolvla_grpc_client:main',
            'smolvla_inproc_client = openarm_deploy.smolvla_inproc_client:main',
            'pi05_inproc_client = openarm_deploy.pi05_inproc_client:main',
            'pi05_openpi_client = openarm_deploy.pi05_openpi_client:main',
        ],
    },
)
