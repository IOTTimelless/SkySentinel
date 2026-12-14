from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'sky_sentinel_motion_test'

setup(
    name=package_name,
    version='0.6.2',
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
    description='SkySentinel M0.6.2 controlled motion test system.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'motion_test_node = sky_sentinel_motion_test.motion_test_node:main',
        ],
    },
)
