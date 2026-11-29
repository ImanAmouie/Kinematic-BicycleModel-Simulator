from glob import glob

from setuptools import setup

package_name = "pose_viewer"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Your Name",
    maintainer_email="you@example.com",
    description="2D viewer for a vehicle pose (x, y, theta) published by students.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "viewer = pose_viewer.viewer_node:main",
            "demo_publisher = pose_viewer.demo_publisher:main",
        ],
    },
)
