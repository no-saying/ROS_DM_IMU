from setuptools import setup
from glob import glob

package_name = "dm_imu"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "dm_imu_node = dm_imu.dm_imu_ros:main",
        ],
    },
)
