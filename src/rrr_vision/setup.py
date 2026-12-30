from glob import glob

from setuptools import find_packages, setup

package_name = "rrr_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lufs Seccus",
    description="Camera and vision nodes for the handwritten-label warehouse",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "camera_node = rrr_vision.camera_node:main",
            "calibrate_node = rrr_vision.calibrate_node:main",
            "label_node = rrr_vision.label_node:main",
            "capture_node = rrr_vision.capture_node:main",
            "lens_calib_node = rrr_vision.lens_calib_node:main",
        ],
    },
)
