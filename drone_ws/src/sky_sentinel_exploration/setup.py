from glob import glob
import os
from setuptools import find_packages, setup

package_name = "sky_sentinel_exploration"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="SkySentinel",
    maintainer_email="dev@skysentinel.local",
    description="SkySentinel M1 Mode A exploration adaptation and supervisor.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "exploration_supervisor = sky_sentinel_exploration.exploration_supervisor:main",
            "gazebo_kinematic_driver = sky_sentinel_exploration.gazebo_kinematic_driver:main",
        ],
    },
)
