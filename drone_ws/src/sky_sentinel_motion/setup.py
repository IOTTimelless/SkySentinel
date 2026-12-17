from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'sky_sentinel_motion'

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
    description='SkySentinel controlled motion, PX4 SITL adapter, safety guard, and simulation motion backend.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'motion_node = sky_sentinel_motion.backends.observe_only.observe_node:main',
            'motion_test_node = sky_sentinel_motion.backends.observe_only.observe_node:main',
            'sitl_motion_node = sky_sentinel_motion.backends.px4_sitl.sitl_motion_node:main',
            'lio_px4_bridge_node = sky_sentinel_motion.backends.px4_sitl.lio_px4_bridge:main',
            'kinematic_driver_node = sky_sentinel_motion.backends.kinematic.driver_node:main',
        ],
    },
)
