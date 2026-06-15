from setuptools import setup

package_name = "g1_grasp_pyroki"

# ament_python 包没有 CMakeLists.txt；ROS2 通过 setup.py 安装 Python 模块和可执行入口。
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        # resource 文件用于让 ROS2 包索引发现这个 Python 包。
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        # 安装 package.xml，ros2 pkg list / ros2 run 等命令需要读取它。
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="g1_grasp_ws",
    maintainer_email="dev@example.com",
    description="PyRoki IK service bridge for G1 grasping.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # ROS2 service 桥接节点：运行在 Foxy/rclpy 对应的系统 Python 中。
            "pyroki_ik_server = g1_grasp_pyroki.pyroki_ik_server:main",
            # PyRoki worker：运行在 conda Python3.10+ 中，一般由 bridge 自动启动。
            "pyroki_worker = g1_grasp_pyroki.pyroki_worker:main",
        ],
    },
)
