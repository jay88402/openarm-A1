from setuptools import find_packages, setup

package_name = 'openarm_data'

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
    description='OpenArm 資料蒐集：收資料 GUI、任務登記表、raw→LeRobot 轉檔。',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # 收資料 GUI（都要 env OPENARM_TASK=<任務> 才會跑）
            'collect_gui = openarm_data.collect_gui:main',
            'collect_pickplace_gui = openarm_data.collect_pickplace_gui:main',
            # 桌機端 writer service（雙機收資料用）
            'writer_server = openarm_data.writer_server:main',
            # raw episodes → LeRobot 資料集
            'convert_raw_to_lerobot = openarm_data.convert_raw_to_lerobot:main',
        ],
    },
)
