from setuptools import find_packages, setup

NAME = "linkerbot_hand_gui"
setup(
    name=NAME,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    package_data={
        NAME: [
            "resources/*.md",
            "resources/*.json",
            "resources/static/*",
            "resources/static/assets/*",
        ]
    },
    scripts=["scripts/hand_web"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{NAME}"]),
        (
            f"share/{NAME}",
            ["package.xml", "README.md", "LICENSE", "LICENSE-tactile-plot"],
        ),
        (f"share/{NAME}/launch", ["launch/hand_gui.launch.py"]),
    ],
    install_requires=["setuptools", "aiohttp>=3.8", "PyYAML"],
    python_requires=">=3.10",
    zip_safe=False,
    maintainer="zhuzhixiang",
    maintainer_email="1849346915@qq.com",
    description="ROS 2 Web console for Linkerbot hands",
    license="MIT",
    license_files=["LICENSE", "LICENSE-tactile-plot"],
    url="https://github.com/linker-bot/linkerbot-hand-ros-sdk",
)
