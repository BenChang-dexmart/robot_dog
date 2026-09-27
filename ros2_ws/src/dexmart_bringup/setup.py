from glob import glob
import os
from setuptools import setup
package_name = "dexmart_bringup"
setup(name=package_name, version="0.1.0", packages=[], data_files=[
    ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
    (f"share/{package_name}", ["package.xml"]),
    (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
], install_requires=["setuptools"], zip_safe=True, maintainer="Dexmart",
maintainer_email="ben.chang@dexmart.local", description="Mock-first quadruped ROS 2 bringup",
license="Proprietary")
