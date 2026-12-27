from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'rover_slam'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CAC 2027 Rover Team',
    maintainer_email='rover-team@example.com',
    description='RTAB-Map RGB-D SLAM + EKF + arena wall filter for CAC 2027.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arena_map_filter = rover_slam.arena_map_filter:main',
        ],
    },
)
