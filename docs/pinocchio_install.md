# Pinocchio 安装说明

Pinocchio 不是 ROS2 core 自带库。ROS2 本身只提供通信、中间件、构建和常用消息体系；Pinocchio 是独立的机器人运动学/动力学库。你的 G1 开发单元上如果已经安装了 `ros-foxy-pinocchio` 或源码版 Pinocchio，本项目可以直接通过 `find_package(pinocchio REQUIRED)` 使用。

## 1. 检查是否已安装

```bash
source /opt/ros/foxy/setup.bash
ros2 pkg list | grep pinocchio || true
pkg-config --modversion pinocchio || true
```

也可以直接在工作区编译验证：

```bash
cd ~/g1_grasp_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select g1_grasp_motion --symlink-install
```

## 2. 优先使用 ROS apt 包

如果系统 apt 源里有 Foxy 对应包，优先安装：

```bash
sudo apt update
sudo apt install ros-foxy-pinocchio ros-foxy-ruckig ros-foxy-eigen3-cmake-module
```

安装后重新编译：

```bash
source /opt/ros/foxy/setup.bash
colcon build --packages-select g1_grasp_motion --symlink-install
```

## 3. 如果 apt 找不到 ros-foxy-pinocchio

ROS2 Foxy 已经较老，不同 Ubuntu/镜像源中可能没有现成 Pinocchio 包。可选方式：

1. 使用 robotpkg 安装 Pinocchio。
2. 从源码安装 Pinocchio 到 `/usr/local`。
3. 使用已带 Pinocchio 的 Docker/Dev Container 编译。

源码安装大致流程如下：

```bash
sudo apt update
sudo apt install -y git cmake build-essential pkg-config \
  libeigen3-dev libboost-all-dev liburdfdom-dev

cd ~/third_party
git clone --recursive https://github.com/stack-of-tasks/pinocchio.git
cd pinocchio
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
make -j$(nproc)
sudo make install
sudo ldconfig
```

如果 CMake 仍找不到 Pinocchio，可以在编译本项目时指定：

```bash
export CMAKE_PREFIX_PATH=/usr/local:$CMAKE_PREFIX_PATH
colcon build --packages-select g1_grasp_motion --symlink-install
```

## 4. Unitree 消息依赖

本项目现在直接发布 `unitree_hg/msg/LowCmd` 并订阅 `unitree_hg/msg/LowState`，因此 G1 开发单元上还必须先 source Unitree ROS2 工作空间，例如：

```bash
source /opt/ros/foxy/setup.bash
source ~/unitree_ros2/install/setup.bash
cd ~/g1_grasp_ws
colcon build --packages-select g1_grasp_motion --symlink-install
```

实际路径以你的 G1 PC 二次开发单元安装位置为准。
