# G1 Grasp Workspace

基于 ROS2 Foxy、Unitree G1、Pinocchio、Ruckig 和 PyRoki 的抓取控制工程。

当前版本不包含感知节点。外部感知或测试程序只需要发布一个目标位姿到：

```text
/g1_grasp/target_pose
```

运动控制默认流程：

```text
target_pose -> PyRoki IK -> Ruckig q/dq/ddq -> Pinocchio RNEA tau_ff -> Unitree LowCmd
```

如果 PyRoki service 不可用或求解失败，C++ 节点会自动回退到 `pinocchio_cpp` IK。

## 启动与逻辑流程

默认启动命令：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py
```

默认会启动：

- `g1_grasp_pyroki/pyroki_ik_server`：ROS2 IK service bridge，提供 `/g1_grasp/solve_ik`。
- `g1_grasp_motion/dual_arm_motion_node`：C++ 运动节点，订阅目标位姿、请求 IK、生成轨迹、发布 Unitree LowCmd。

如果启用外部感知接入：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py start_target_bridge:=true
```

还会启动：

- `g1_grasp_perception/target_pose_bridge`：接收 conda 感知程序发来的 TCP JSON 位姿，并发布 `/g1_grasp/target_pose`。

整体流程图：

```mermaid
flowchart TD
  A[启动 grasp_pipeline.launch.py] --> B{start_target_bridge?}
  B -- true --> C[target_pose_bridge<br/>系统 Python3.8 + rclpy]
  B -- false --> D[手动或外部 ROS2 发布<br/>/g1_grasp/target_pose]

  P[conda 感知程序<br/>D435i/检测/定位] -->|TCP JSON: 目标抓取位姿| C
  C -->|发布 PoseStamped| T[/g1_grasp/target_pose/]
  D --> T

  A --> I[pyroki_ik_server<br/>系统 Python3.8 + rclpy]
  I -->|stdin/stdout JSON| W[pyroki_worker<br/>conda Python3.10 + PyRoki/JAX]
  W -->|q_solution/joint_names/motor_indices| I

  A --> M[dual_arm_motion_node<br/>C++ ROS2]
  M -->|订阅| T
  T --> M
  M -->|调用 service| S[/g1_grasp/solve_ik/]
  S --> I
  I -->|IK response| M
  M --> R[Ruckig 生成 q/dq/ddq]
  R --> F[Pinocchio RNEA 计算 tau_ff]
  F --> L{dry_run=false<br/>enable_lowcmd=true?}
  L -- false --> X[只规划/打印日志<br/>不发有效 LowCmd]
  L -- true --> U[发布 unitree_hg/LowCmd<br/>驱动双臂电机]
```

核心逻辑顺序：

1. `dual_arm_motion_node` 启动后加载 G1 URDF，并订阅 `lowstate`、`/joint_states`、`/g1_grasp/target_pose`。
2. 节点通过 Unitree 官方 `MotionSwitchClient` 检查并释放高层运动服务。
3. 收到一次 `/g1_grasp/target_pose` 后，读取当前低层电机角度作为 IK seed。
4. 若 `ik_backend=pyroki`，调用 `/g1_grasp/solve_ik`；否则直接用 C++ Pinocchio IK。
5. PyRoki service bridge 把 ROS2 IK 请求转成 JSON，交给 conda Python3.10 的 `pyroki_worker` 求解。
6. IK 返回目标关节角 `q_solution` 后，C++ 节点用 Ruckig 生成连续轨迹。
7. 每个轨迹采样点用 Pinocchio RNEA 计算前馈力矩 `tau_ff`。
8. 只有同时满足 `dry_run=false` 和 `enable_lowcmd=true` 时，才发布有效 Unitree `LowCmd`。

## 目录结构

- `src/g1_grasp_interfaces`: 自定义 `SolveIk.srv`。
- `src/g1_grasp_pyroki`: PyRoki IK service。
- `src/g1_grasp_motion`: C++ 低层运动控制节点，发布 `unitree_hg/msg/LowCmd`。
- `src/g1_grasp_bringup`: 启动文件。
- `src/g1_grasp_motion/models`: 放置 G1 URDF。
- `docs/pinocchio_install.md`: Pinocchio/Ruckig 安装说明。

## 放置 G1 URDF

你可以手动下载 Unitree 官方 G1 29DOF URDF。当前默认使用带 Inspire hand 的 DFQ 模型，并放到：

```text
src/g1_grasp_motion/models/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf
```

官方来源：

```text
https://github.com/unitreerobotics/unitree_rl_gym/tree/main/resources/robots/g1_description
```

仓库也提供脚本：

```bash
./scripts/download_g1_urdf.sh
```

## 依赖安装

G1 PC 二次开发单元上需要先有：

```bash
source /opt/ros/foxy/setup.bash
source ~/unitree_ros2/install/setup.bash
export UNITREE_ROS2_ROOT=~/unitree_ros2
```

`g1_grasp_motion` 现在强依赖宇树官方 G1 motion switch client：

```cpp
#include "g1/g1_motion_switch_client.hpp"
```

因此编译环境必须能找到 Unitree 官方示例中的该头文件。这样做是为了确保实机低层控制前一定执行 `CheckMode()` / `ReleaseMode()`，不会静默跳过高层运动服务释放。

如果你的 Unitree ROS2 源码目录不是 `~/unitree_ros2`，请改成实际路径，例如：

```bash
export UNITREE_ROS2_ROOT=/home/unitree/unitree_ros2
```

也可以在编译时直接指定 include 目录：

```bash
colcon build --symlink-install --cmake-args \
  -DUNITREE_ROS2_INCLUDE_DIR=/absolute/path/to/unitree_ros2/example/src/include
```

安装 Pinocchio/Ruckig：

```bash
sudo apt update
sudo apt install ros-foxy-pinocchio ros-foxy-ruckig ros-foxy-eigen3-cmake-module
```

安装 PyRoki。假设源码在 `~/pyroki-main`：

```bash
cd ~/pyroki-main
python3 -m pip install -e .
```

如果 G1 上没有 pip：

```bash
sudo apt install python3-pip
```

## 使用 Miniconda 安装 PyRoki

PyRoki 当前不支持 Python 3.8，通常需要 Python 3.10+；而 ROS2 Foxy 在 Ubuntu 20.04 上默认绑定 Python 3.8。

因此不要尝试在同一个 Python 进程里同时运行 `rclpy` 和 `pyroki`。本工程采用分进程方案：

- `pyroki_ik_server`：ROS2 service 桥接节点，运行在系统 Python3.8 中，只负责 `rclpy`。
- `pyroki_worker`：PyRoki 求解 worker，运行在 conda Python3.10+ 中，负责加载 PyRoki、URDF 和 RobotCollision。
- 两个进程通过 stdin/stdout JSON 通信，对 C++ motion 节点仍然表现为 `/g1_grasp/solve_ik` 这个普通 ROS2 service。

创建环境：

```bash
conda create -n g1_pyroki python=3.10 -y
conda activate g1_pyroki
python -m pip install -U pip
```

安装 PyRoki。假设 PyRoki 源码在 `~/pyroki-main`：

```bash
cd ~/pyroki-main
python -m pip install -e .
```

检查 conda 环境里的 PyRoki：

```bash
conda activate g1_pyroki
python -c "import pyroki; print('pyroki ok')"
```

退出 conda，回到系统 ROS2 环境编译本工作区。不要用 conda Python3.10 编译 Foxy 的 `rclpy` 包：

```bash
conda deactivate
cd ~/g1_grasp_ws
source /opt/ros/foxy/setup.bash
source ~/unitree_ros2/install/setup.bash
export UNITREE_ROS2_ROOT=~/unitree_ros2
colcon build --symlink-install
source install/setup.bash
```

运行前设置 `G1_PYROKI_PYTHON`，让 ROS2 bridge 知道用哪个 conda Python 启动 PyRoki worker：

```bash
export G1_PYROKI_PYTHON=$HOME/miniconda3/envs/g1_pyroki/bin/python
```

然后检查系统 ROS2 Python 可以 import `rclpy`：

```bash
python -c "import rclpy; print('rclpy ok')"
```

启动默认 pipeline：

```bash
cd ~/g1_grasp_ws
source /opt/ros/foxy/setup.bash
source ~/unitree_ros2/install/setup.bash
export UNITREE_ROS2_ROOT=~/unitree_ros2
source install/setup.bash
export G1_PYROKI_PYTHON=$HOME/miniconda3/envs/g1_pyroki/bin/python
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py
```

说明：

- 不再使用 `-DPython3_EXECUTABLE=$CONDA_PREFIX/bin/python` 编译整个工作区，因为 Foxy 的 `rclpy` 不是给 Python3.10 构建的。
- `G1_PYROKI_PYTHON` 只影响 PyRoki worker 子进程，不影响 ROS2 bridge 节点本身。
- 如果没有设置 `G1_PYROKI_PYTHON`，bridge 会退回当前 Python，并在日志中警告；这通常会因为 Python3.8 不支持 PyRoki 而失败。

## 编译全部包

在工作区根目录编译，也就是 `~/g1_grasp_ws`，不是进入某一个包目录编译。
ROS2 工作区根目录通常没有 `CMakeLists.txt`，这是正常的；`colcon` 会自动扫描 `src/` 下的每个 ROS2 package。

```bash
source /opt/ros/foxy/setup.bash
source ~/unitree_ros2/install/setup.bash
export UNITREE_ROS2_ROOT=~/unitree_ros2
colcon build --symlink-install
source install/setup.bash
```

`colcon build --symlink-install` 含义：

- `colcon build`：从当前工作区根目录开始，查找 `src/` 下所有 ROS2 包，并按依赖顺序编译。
- `--symlink-install`：安装 Python 脚本、launch 文件、配置文件时尽量使用软链接，而不是复制文件。
- 好处：改 Python/launch/config 后通常不用重新 build，只需要重新启动节点；C++ 源码改动仍然需要重新 `colcon build`。
- 编译完成后必须 `source install/setup.bash`，让当前终端认识新生成的包、节点、service 类型。

单独编译接口包：

```bash
colcon build --packages-select g1_grasp_interfaces --symlink-install
source install/setup.bash
```

单独编译 PyRoki service 包：

```bash
colcon build --packages-select g1_grasp_pyroki --symlink-install
source install/setup.bash
```

单独编译 C++ 运动控制包：

```bash
colcon build --packages-select g1_grasp_motion --symlink-install
source install/setup.bash
```

单独编译 bringup 包：

```bash
colcon build --packages-select g1_grasp_bringup --symlink-install
source install/setup.bash
```

## 默认启动

默认参数已经设置为安全干跑：

```text
active_arm=right
ik_backend=pyroki
start_pyroki_ik=true
dry_run=true
enable_lowcmd=false
urdf_path=<g1_grasp_motion share>/models/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf
```

因此一般直接运行：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py
```

这会启动：

- `g1_grasp_pyroki/pyroki_ik_server`
- `g1_grasp_motion/dual_arm_motion_node`

默认不会真正发布有效低层电机控制命令。

## 常用启动方式

右臂抓取，默认 PyRoki，安全干跑：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py
```

左臂抓取：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py active_arm:=left
```

双臂同时抓取：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py active_arm:=both
```

使用 C++ Pinocchio IK，不启动 PyRoki service：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py \
  ik_backend:=pinocchio_cpp \
  start_pyroki_ik:=false
```

指定其他 URDF：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py \
  urdf_path:=/absolute/path/to/g1_29dof.urdf
```

实机发送 LowCmd。请确认机器人安全支撑、急停可用、`lowstate` 正常、高层运动服务已释放：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py \
  dry_run:=false \
  enable_lowcmd:=true
```

## 单独启动节点

单独启动 PyRoki IK service：

```bash
ros2 run g1_grasp_pyroki pyroki_ik_server \
  --ros-args \
  -p urdf_path:=/absolute/path/to/g1_29dof.urdf
```

单独启动 C++ 低层运动节点，使用 PyRoki service：

```bash
ros2 run g1_grasp_motion dual_arm_motion_node \
  --ros-args \
  -p urdf_path:=/absolute/path/to/g1_29dof.urdf \
  -p ik_backend:=pyroki \
  -p active_arm:=right
```

单独启动 C++ 低层运动节点，使用 C++ Pinocchio IK：

```bash
ros2 run g1_grasp_motion dual_arm_motion_node \
  --ros-args \
  -p urdf_path:=/absolute/path/to/g1_29dof.urdf \
  -p ik_backend:=pinocchio_cpp \
  -p active_arm:=right
```

## 发布一次目标位姿测试

示例：

```bash
ros2 topic pub --once /g1_grasp/target_pose geometry_msgs/msg/PoseStamped "{
  header: {frame_id: 'pelvis'},
  pose: {
    position: {x: 0.35, y: -0.20, z: 0.80},
    orientation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

当前设计就是收到一次目标位姿，生成一次 `current -> grasp` 轨迹。目标发布方可以只发布一次，但必须在 motion 节点启动并订阅后发布。

## 外部感知程序接入

如果目标位姿由 conda Python3.10 感知程序计算得到，推荐让感知程序只负责 D435i 采集、识别和定位，不直接 import `rclpy`。

本工程提供一个很薄的 ROS2 bridge：

```text
conda 感知程序
  -> TCP JSON
  -> g1_grasp_perception/target_pose_bridge
  -> /g1_grasp/target_pose
  -> g1_grasp_motion/dual_arm_motion_node
```

启动 bridge：

```bash
ros2 launch g1_grasp_bringup grasp_pipeline.launch.py start_target_bridge:=true
```

bridge 默认监听本机：

```text
127.0.0.1:50052
```

conda 感知程序识别到目标后，只需要发送一行 JSON，bridge 会发布一次 `/g1_grasp/target_pose`：

```json
{
  "frame_id": "pelvis",
  "position": {"x": 0.35, "y": -0.20, "z": 0.80},
  "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
  "confidence": 0.92
}
```

最小 Python 发送示例：

```python
import json
import socket

pose = {
    "frame_id": "pelvis",
    "position": {"x": 0.35, "y": -0.20, "z": 0.80},
    "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
    "confidence": 0.92,
}

with socket.create_connection(("127.0.0.1", 50052), timeout=2.0) as sock:
    sock.sendall((json.dumps(pose) + "\n").encode("utf-8"))
    print(sock.recv(4096).decode("utf-8"))
```

注意：这里的 `frame_id` 推荐先使用 `pelvis`。如果感知程序从相机坐标系得到目标位姿，需要先在感知程序内部用手眼外参转换到 `pelvis` 后再发送。

## 查看状态

查看 Unitree 低层状态：

```bash
ros2 topic echo /lowstate
```

查看 IK service：

```bash
ros2 service list | grep solve_ik
```

查看节点：

```bash
ros2 node list
```

## 说明

- `active_arm:=left/right/both` 控制左臂、右臂或双臂。
- 单臂模式只写对应 7 个电机。
- 双臂模式写 15-28 号双臂电机。
- 非参与电机默认保持当前 `q`，`kp/kd/tau` 为 0，不主动接管腿和腰。
- 当前不做碰撞检测、手眼标定或自动左右手选择。
