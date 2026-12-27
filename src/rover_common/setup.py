import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_common'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Terrain Rover Team',
    maintainer_email='maintainer@example.com',
    description='Shared Python utilities (transforms, point clouds, QoS profiles, config loading) for the terrain rover.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
