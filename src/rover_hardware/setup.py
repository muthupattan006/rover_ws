import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Terrain Rover Team',
    maintainer_email='maintainer@example.com',
    description='Hardware abstraction for the rover base: skid-steer kinematics, command watchdog, software e-stop and replaceable motor-driver interface (mock driver until the motor controller is known).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'base_controller = rover_hardware.base_controller_node:main',
            'encoder_monitor = rover_hardware.encoder_monitor:main',
            'mpu6050 = rover_hardware.mpu6050_node:main',
            'vo_fuser = rover_hardware.vo_fuser:main',
            'gyro_bias_tracker = rover_hardware.gyro_bias_tracker:main',
        ],
    },
)
