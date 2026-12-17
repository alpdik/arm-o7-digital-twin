from glob import glob
from setuptools import setup

package_name = "arm_o7_depth"

setup(
    name=package_name,
    version="0.1.0",
    packages=["arm_o7_depth"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz.in")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ARM O7 Twin Maintainers",
    maintainer_email="maintainer@example.com",
    description="ASUS Xtion Pro (Live) depth camera in RViz; red bronchoscope tracking -> arm joint 3.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "red_tracker = arm_o7_depth.red_tracker:main",
            "depth_teleop = arm_o7_depth.depth_teleop:main",
        ],
    },
)
