from glob import glob

from setuptools import find_packages, setup

package_name = "rrr_arm_hmi"

setup(
    name=package_name,
    version="2.0.0",
    packages=find_packages(exclude=["test"]),
    package_data={"rrr_arm_hmi": ["data/*.urdf"]},
    include_package_data=True,
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lufs Seccus",
    description="Operator HMI and simulator for the RRR arm (ROS 2)",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "hmi_node = rrr_arm_hmi.hmi_node:main",
            "arm_sim_node = rrr_arm_hmi.arm_sim_node:main",
            "so101_node = rrr_arm_hmi.so101_node:main",
        ],
    },
)
