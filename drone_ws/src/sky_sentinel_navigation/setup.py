from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'sky_sentinel_navigation'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SkySentinel Team',
    maintainer_email='dev@skysentinel.local',
    description='SkySentinel 3D global planning, local avoidance, bounded recovery, and route arbitration.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'planning_worker_node = sky_sentinel_navigation.ros_interface.planning_worker_node:main',
            'route_planner_node = sky_sentinel_navigation.ros_interface.route_planner_node:main',
        ],
    },
)
