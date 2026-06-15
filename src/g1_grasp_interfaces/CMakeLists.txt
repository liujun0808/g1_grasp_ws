cmake_minimum_required(VERSION 3.5)
project(g1_grasp_interfaces)

# ament_cmake 是 CMake 类型 ROS2 包的基础构建系统。
find_package(ament_cmake REQUIRED)

# SolveIk.srv 内部使用 geometry_msgs/PoseStamped，所以生成接口时需要声明这个依赖。
find_package(geometry_msgs REQUIRED)

# rosidl_default_generators 负责把 .srv/.msg/.action 文件生成 C++/Python 可用代码。
find_package(rosidl_default_generators REQUIRED)

# 这里声明本包要生成的 service 接口。
# 编译后会生成：
# - C++ 头文件：g1_grasp_interfaces/srv/solve_ik.hpp
# - Python 模块：g1_grasp_interfaces.srv.SolveIk
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SolveIk.srv"
  DEPENDENCIES geometry_msgs
)

# 其他包运行时需要找到本包生成的接口类型，因此导出 rosidl_default_runtime。
ament_export_dependencies(rosidl_default_runtime)

# ament_package() 必须放在最后，用于生成 ROS2 包索引和安装元信息。
ament_package()
