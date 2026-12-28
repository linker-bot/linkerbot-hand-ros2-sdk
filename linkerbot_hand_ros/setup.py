from glob import glob

from setuptools import find_packages, setup

PACKAGE_NAME = "linkerbot_hand_ros"

setup(
    name=PACKAGE_NAME,
    version="3.0.0",
    packages=find_packages(exclude=("tests",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
        (
            f"share/{PACKAGE_NAME}",
            ["package.xml", "README.md", "README_zh.md", "LICENSE"],
        ),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE_NAME}/config", glob("config/*.yaml")),
        (f"share/{PACKAGE_NAME}/docs", glob("docs/*.md")),
        (f"share/{PACKAGE_NAME}/docs/zh", glob("docs/zh/*.md")),
    ],
    install_requires=[
        "setuptools",
        "PyYAML>=6",
        "linkerbot-hand==2.1.0",
        "linkerbot-transport==2.1.0",
    ],
    extras_require={"test": ["pytest"], "rs485": ["linkerbot-hand[rs485]==2.1.0"]},
    python_requires=">=3.10",
    zip_safe=True,
    maintainer="zhuzhixiang",
    maintainer_email="1849346915@qq.com",
    description="ROS 2 driver for Linkerbot dexterous hands",
    license="MIT",
    license_files=["LICENSE"],
    entry_points={
        "console_scripts": [
            "hand_node = linkerbot_hand_ros.node:main",
            "hand_container = linkerbot_hand_ros.multi_device:main",
            "angle_command = linkerbot_hand_ros.examples.angle_command:main",
            "angle_controller = linkerbot_hand_ros.examples.angle_controller:main",
            (
                "frequency_benchmark = "
                "linkerbot_hand_ros.examples.frequency_benchmark:main"
            ),
            "state_monitor = linkerbot_hand_ros.examples.state_monitor:main",
        ],
    },
)
