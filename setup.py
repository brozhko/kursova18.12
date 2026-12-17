from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'uav_obstacle_avoidance'
setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pavlo',
    maintainer_email='pavlo@lpnu.ua',
    description='Autonomous UAV navigation with Weighted A* for Route R02 (Variant 2)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'r02_mission_node = uav_obstacle_avoidance.mission_node:main',
            'spawn_dynamic_obstacle = uav_obstacle_avoidance.spawn_dynamic_obstacle:main',
        ],
    },
)
