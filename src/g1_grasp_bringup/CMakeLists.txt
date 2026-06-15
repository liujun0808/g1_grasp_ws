cmake_minimum_required(VERSION 3.5)
project(g1_grasp_bringup)

# bringup 包本身不编译 C++ 节点，只负责安装 launch 文件。
# 因此只需要 ament_cmake，不需要 find_package(rclcpp) 等运行库。
find_package(ament_cmake REQUIRED)

# 将 launch/ 目录安装到 install/share/g1_grasp_bringup/launch。
# 这样 ros2 launch g1_grasp_bringup grasp_pipeline.launch.py 才能找到启动文件。
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 注册 ROS2 包。即使没有可执行文件，launch-only 包也必须调用 ament_package()。
ament_package()
