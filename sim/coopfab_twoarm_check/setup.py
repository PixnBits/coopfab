# SPDX-License-Identifier: Apache-2.0

import os
from glob import glob

from setuptools import find_packages, setup

package_name = "coopfab_twoarm_check"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*launch.py")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "parts"), glob("parts/*")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CoopFab",
    maintainer_email="coopfab@localhost",
    description="Headless dual SO-101 shared-band check. Mock hardware is the default; Gazebo is optional.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "watchdog = coopfab_twoarm_check.watchdog:main",
            "fake_print_head = coopfab_twoarm_check.print_head:main",
            "retry_spawner = coopfab_twoarm_check.retry_spawner:main",
            "lifecycle_bringup = coopfab_twoarm_check.lifecycle_bringup:main",
            "floor_coordinator = coopfab_twoarm_check.floor_node:main",
            "fleet_coordinator = coopfab_twoarm_check.fleet_node:main",
            "shared_part_coordinator = coopfab_twoarm_check.shared_part_node:main",
        ],
    },
)
