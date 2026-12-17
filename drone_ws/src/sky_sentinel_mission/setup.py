from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'sky_sentinel_mission'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SkySentinel Team',
    maintainer_email='dev@skysentinel.local',
    description='SkySentinel exploration-to-navigation mission orchestration package.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_orchestrator_node = sky_sentinel_mission.ros_interface.mission_orchestrator_node:main',
            'inspection_mission_node = sky_sentinel_mission.ros_interface.inspection_mission_node:main',
        ],
    },
)
