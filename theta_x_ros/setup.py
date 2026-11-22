from setuptools import find_packages, setup

setup(
    name="theta_x_ros",
    version="0.1.0",
    packages=find_packages(),
    entry_points={"console_scripts": [
        "theta_camera = theta_x_ros.theta_node:main",
        "camera_mcap_recorder = theta_x_ros.recorder_node:main",
    ]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/theta_x_ros"]),
        ("share/theta_x_ros", ["package.xml"]),
    ],
)
