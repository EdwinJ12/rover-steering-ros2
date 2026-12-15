import os
from glob import glob

from setuptools import find_packages, setup

package_name = "rover_steering"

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
    maintainer="Edwin Joseph",
    maintainer_email="edwinjosephej007@gmail.com",
    description="Four-mode steering controller for a six-wheel all-wheel-steer rover.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "steering_node = rover_steering.steering_node:main",
            "sim_node = rover_steering.sim_node:main",
        ],
    },
)
