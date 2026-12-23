from setuptools import find_packages, setup

package_name = "kinova_arm_demo"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/arm_demo.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Bo Shang",
    maintainer_email="cnpcshangbo@gmail.com",
    description="7-DOF Gen3-inspired arm demo (ROS2 practice project, Dec 2026).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "trajectory_publisher = kinova_arm_demo.trajectory_publisher:main",
            "arm_controller = kinova_arm_demo.arm_controller:main",
        ],
    },
)
