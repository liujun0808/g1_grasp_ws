from setuptools import setup

package_name = "g1_grasp_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="g1_grasp_ws",
    maintainer_email="dev@example.com",
    description="ROS2 target pose bridge for external perception processes.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "target_pose_bridge = g1_grasp_perception.target_pose_bridge:main",
            "yolo_grasp_node = g1_grasp_perception.yolo_grasp_node:main",
        ],
    },
)
