from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur_with_gripper_handeye_calibration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装 launch 文件
        (os.path.join('share/', package_name, 'launch'), glob('launch/*.launch.*')),
        # 安装 configs 文件
        # (os.path.join('share', package_name, 'configs'), glob('configs/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ender',
    maintainer_email='ender@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "aruco_tf = ur_with_gripper_handeye_calibration.aruco_tf_node:main",
            'handeye_tf_publisher = ur_with_gripper_handeye_calibration.handeye_tf_pubulisher:main'
        ],
    },
)
