import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_teleoperation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Terrain Rover Team',
    maintainer_email='maintainer@example.com',
    description='Safe keyboard and EvoFox Elite X2 Pro joystick teleoperation: deadman/timeout safety, speed limits, zero on exit.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_teleop = rover_teleoperation.keyboard_teleop_node:main',
            'joy_teleop = rover_teleoperation.joy_teleop_node:main',
        ],
    },
)
