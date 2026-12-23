from setuptools import setup
package_name = "aimob_lidar_camera"
setup(
    name=package_name, version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/capture.launch.py"]),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Bo Shang", maintainer_email="bshang@umd.edu",
    description="ROS2 practice synthetic LiDAR+camera capture (Dec 2026)",
    license="MIT",
    entry_points={"console_scripts": [
        "synthetic_sensor_node = "
        "aimob_lidar_camera.synthetic_sensor_node:main",
        "sync_monitor_node = aimob_lidar_camera.sync_monitor_node:main",
    ]},
)
