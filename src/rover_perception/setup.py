from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'rover_perception'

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
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='CAC 2027 Rover Team',
    maintainer_email='rover-team@example.com',
    description='Orbbec Gemini E perception and terrain obstacle detection for CAC 2027.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'terrain_obstacle_detector = rover_perception.terrain_obstacle_detector:main',
            'apriltag_localizer = rover_perception.apriltag_localizer:main',
            'mock_sensor_sim = rover_perception.mock_sensor_sim:main',
        ],
    },
)
