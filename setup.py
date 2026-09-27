from glob import glob
import os

from setuptools import find_packages, setup

package_name = "can_control"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=("tests", "tests.*", "ros2_ws", "ros2_ws.*")),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.json")),
    ],
    install_requires=["setuptools", "python-can>=4.6,<5"],
    zip_safe=True,
    maintainer="Dexmart",
    maintainer_email="ben.chang@dexmart.local",
    description="Raw MIT PJI106 and HI14 ROS 2 drivers with a commissioning GUI",
    license="Proprietary",
    entry_points={"console_scripts": [
        "dexmart_motor_driver = can_control.ros2.motor_node:main",
        "dexmart_imu_driver = can_control.ros2.imu_node:main",
        "dexmart_ros_gui = can_control.ros2.gui:main",
        "dexmart_direct_gui = can_control.mit_panel:main",
    ]},
)
