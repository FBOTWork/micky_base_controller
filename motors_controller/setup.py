from setuptools import setup
import os
import glob

package_name = 'motors_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],

    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.py')),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='fbot',
    description='Motor controller node',
    license='Apache 2.0',

    entry_points={
        'console_scripts': [
        'inverse_kinematic = motors_controller.inverse_kinematic:main',
        'imu_odom_node = motors_controller.imu_odom_node:main',
        'arm_estop = motors_controller.arm_estop:main',
        'battery_alarm = motors_controller.battery_alarm:main',
        ],
    },
)