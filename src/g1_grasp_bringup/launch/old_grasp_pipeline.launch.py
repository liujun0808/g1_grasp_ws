from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # LaunchConfiguration 是 ROS2 launch 的“可替换参数”。
    # 这些值来自下面 DeclareLaunchArgument 的默认值，也可以在命令行用 xxx:=yyy 覆盖。
    dry_run = LaunchConfiguration("dry_run")
    active_arm = LaunchConfiguration("active_arm")
    ik_backend = LaunchConfiguration("ik_backend")
    start_pyroki_ik = LaunchConfiguration("start_pyroki_ik")
    start_target_bridge = LaunchConfiguration("start_target_bridge")
    urdf_path = LaunchConfiguration("urdf_path")
    lowcmd_topic = LaunchConfiguration("lowcmd_topic")
    lowstate_topic = LaunchConfiguration("lowstate_topic")
    enable_lowcmd = LaunchConfiguration("enable_lowcmd")
    auto_release_motion_service = LaunchConfiguration("auto_release_motion_service")
    pyroki_python_executable = LaunchConfiguration("pyroki_python_executable")
    target_bridge_host = LaunchConfiguration("target_bridge_host")
    target_bridge_port = LaunchConfiguration("target_bridge_port")

    return LaunchDescription([
        # 安全默认值：只规划，不真正接管电机。
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("enable_lowcmd", default_value="false"),
        DeclareLaunchArgument("auto_release_motion_service", default_value="false"),
        # active_arm 支持 right/left/both。默认先调右臂。
        DeclareLaunchArgument("active_arm", default_value="right"),

        # 默认使用 PyRoki service 做 IK；C++ 内部仍保留 Pinocchio fallback。
        DeclareLaunchArgument("ik_backend", default_value="pyroki"),
        DeclareLaunchArgument("start_pyroki_ik", default_value="true"),

        # 感知目标位姿 bridge 默认不启动；需要 conda 感知程序接入时再打开。
        DeclareLaunchArgument("start_target_bridge", default_value="false"),
        DeclareLaunchArgument("target_bridge_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("target_bridge_port", default_value="50052"),

        # 默认 URDF 使用带 Inspire hand DFQ 的模型。
        DeclareLaunchArgument(
            "urdf_path",
            default_value=PathJoinSubstitution([
                FindPackageShare("g1_grasp_motion"),
                "models",
                "g1_description",
                "g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf",
            ]),
        ),

        # Unitree 官方低层话题名。
        DeclareLaunchArgument("lowcmd_topic", default_value="lowcmd"),
        DeclareLaunchArgument("lowstate_topic", default_value="lowstate"),

        # PyRoki 需要 Python3.10+，而 ROS2 Foxy/rclpy 通常是 Python3.8。
        # 默认读取环境变量 G1_PYROKI_PYTHON，例如 ~/miniconda3/envs/g1_pyroki/bin/python。
        DeclareLaunchArgument(
            "pyroki_python_executable",
            default_value=EnvironmentVariable("G1_PYROKI_PYTHON", default_value=""),
        ),

        # 可选：目标位姿 bridge。conda 感知程序通过 TCP JSON 发目标位姿到这里，
        # bridge 再发布 /g1_grasp/target_pose，C++ motion 节点订阅后触发规划。
        Node(
            package="g1_grasp_perception",
            executable="target_pose_bridge",
            name="target_pose_bridge",
            output="screen",
            condition=IfCondition(start_target_bridge),
            parameters=[{
                "listen_host": target_bridge_host,
                "listen_port": target_bridge_port,
                "target_pose_topic": "/g1_grasp/target_pose",
                "default_frame_id": "pelvis",
            }],
        ),

        # PyRoki IK service bridge：ROS2 service 在系统 Python 中，PyRoki worker 在 conda Python 中。
        Node(
            package="g1_grasp_pyroki",
            executable="pyroki_ik_server",
            name="pyroki_ik_server",
            output="screen",
            condition=IfCondition(start_pyroki_ik),
            parameters=[{
                "urdf_path": urdf_path,
                "service_name": "/g1_grasp/solve_ik",
                "pyroki_python_executable": pyroki_python_executable,
            }],
        ),

        # C++ motion 节点：接收目标位姿，调用 IK，生成轨迹，填 Unitree LowCmd。
        Node(
            package="g1_grasp_motion",
            executable="dual_arm_motion_node",
            name="dual_arm_motion",
            output="screen",
            parameters=[{
                "dry_run": dry_run,
                "enable_lowcmd": enable_lowcmd,
                "auto_release_motion_service": auto_release_motion_service,
                "active_arm": active_arm,
                "ik_backend": ik_backend,
                "urdf_path": urdf_path,
                "target_pose_topic": "/g1_grasp/target_pose",
                "ik_service_name": "/g1_grasp/solve_ik",
                "ik_service_wait_timeout_sec": 5.0,
                "lowcmd_topic": lowcmd_topic,
                "lowstate_topic": lowstate_topic,
            }],
        ),
    ])
