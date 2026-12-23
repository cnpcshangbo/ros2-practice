from setuptools import find_packages, setup

package_name = "quadruped_demo"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/demo.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Bo Shang",
    maintainer_email="cnpcshangbo@gmail.com",
    description="Dec 2026 ROS2 practice: Go2 MuJoCo trot gait via /cmd_vel",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "cmd_vel_publisher = quadruped_demo.cmd_vel_publisher:main",
            "quadruped_controller = quadruped_demo.quadruped_controller:main",
            "odom_monitor = quadruped_demo.odom_monitor:main",
        ],
    },
)
