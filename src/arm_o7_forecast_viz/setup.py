from glob import glob
from setuptools import find_packages, setup


package_name = "arm_o7_forecast_viz"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*.xacro")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/tools", glob("tools/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ARM O7 Twin Maintainers",
    maintainer_email="maintainer@example.com",
    description="Show glove GRU/LSTM forecasts as O7 hands in RViz (test-set replay or live glove).",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "forecast_viz = arm_o7_forecast_viz.viz_node:main",
        ],
    },
)
