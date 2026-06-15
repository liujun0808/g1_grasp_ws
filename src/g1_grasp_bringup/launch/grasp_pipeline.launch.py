from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # LaunchConfiguration 是 ROS2 launch 的可替换参数。
    # 命令行可以用 xxx:=yyy 覆盖下面 DeclareLaunchArgument 的默认值。
    dry_run = LaunchConfiguration("dry_run")
    active_arm = LaunchConfiguration("active_arm")
    ik_backend = LaunchConfiguration("ik_backend")
    start_pyroki_ik = LaunchConfiguration("start_pyroki_ik")
    start_target_bridge = LaunchConfiguration("start_target_bridge")
    start_yolo_perception = LaunchConfiguration("start_yolo_perception")
    start_inspire_hand_service = LaunchConfiguration("start_inspire_hand_service")
    urdf_path = LaunchConfiguration("urdf_path")
    lowcmd_topic = LaunchConfiguration("lowcmd_topic")
    lowstate_topic = LaunchConfiguration("lowstate_topic")
    enable_lowcmd = LaunchConfiguration("enable_lowcmd")
    pyroki_python_executable = LaunchConfiguration("pyroki_python_executable")
    target_bridge_host = LaunchConfiguration("target_bridge_host")
    target_bridge_port = LaunchConfiguration("target_bridge_port")
    yolo_model_path = LaunchConfiguration("yolo_model_path")
    yolo_target_class = LaunchConfiguration("yolo_target_class")
    yolo_debug_path = LaunchConfiguration("yolo_debug_path")
    yolo_color_topic = LaunchConfiguration("yolo_color_topic")
    yolo_depth_topic = LaunchConfiguration("yolo_depth_topic")
    yolo_camera_info_topic = LaunchConfiguration("yolo_camera_info_topic")
    inspire_hand_service_dir = LaunchConfiguration("inspire_hand_service_dir")
    inspire_hand_sudo_password = LaunchConfiguration("inspire_hand_sudo_password")
    use_pyroki_for_grasp = LaunchConfiguration("use_pyroki_for_grasp")
    pregrasp_grasp_wait_sec = LaunchConfiguration("pregrasp_grasp_wait_sec")

    return LaunchDescription([
        # 安全默认值：只规划，不真正发送电机控制。
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("enable_lowcmd", default_value="false"),

        # active_arm 支持 right/left/both。
        DeclareLaunchArgument("active_arm", default_value="right"),

        # 默认使用 PyRoki service 做 IK，C++ 内部仍保留 Pinocchio fallback。
        DeclareLaunchArgument("ik_backend", default_value="pyroki"),
        DeclareLaunchArgument("start_pyroki_ik", default_value="true"),
        DeclareLaunchArgument("use_pyroki_for_grasp", default_value="false"),
        DeclareLaunchArgument("pregrasp_grasp_wait_sec", default_value="1.0"),

        # 可选感知入口：target_bridge 是 TCP JSON 入口，yolo_perception 是 ROS2 图像入口。
        DeclareLaunchArgument("start_target_bridge", default_value="false"),
        DeclareLaunchArgument("start_yolo_perception", default_value="false"),
        DeclareLaunchArgument("start_inspire_hand_service", default_value="true"),
        DeclareLaunchArgument("target_bridge_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("target_bridge_port", default_value="50052"),
        DeclareLaunchArgument("yolo_model_path", default_value="models/yolo/yolo11n.pt"),
        DeclareLaunchArgument("yolo_target_class", default_value="remote"),
        DeclareLaunchArgument("yolo_debug_path", default_value="src/g1_grasp_perception/debug/yolo_debug.jpg"),

        # RealSense ROS2 驱动发布的话题名；如果你的驱动实际话题不同，launch 时覆盖这三个参数。
        DeclareLaunchArgument("yolo_color_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("yolo_depth_topic", default_value="/camera/aligned_depth_to_color/image_raw"),
        DeclareLaunchArgument("yolo_camera_info_topic", default_value="/camera/color/camera_info"),

        # Inspire hand serial-to-DDS service. This process converts rt/inspire/cmd into
        # serial commands for the RH56 hands, so it must be running before hand commands work.
        DeclareLaunchArgument(
            "inspire_hand_service_dir",
            default_value="/home/unitree/liujun/dfx_inspire_service-master/build",
        ),
        DeclareLaunchArgument("inspire_hand_sudo_password", default_value="123"),

        # 默认 URDF 使用带 Inspire hand DFQ 的 G1 模型。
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

        # PyRoki 需要 Python3.10+；ROS2 Foxy/rclpy 通常是系统 Python3.8。
        # 默认读取环境变量 G1_PYROKI_PYTHON，例如 ~/miniconda3/envs/py310/bin/python。
        DeclareLaunchArgument(
            "pyroki_python_executable",
            default_value=EnvironmentVariable("G1_PYROKI_PYTHON", default_value=""),
        ),

        ExecuteProcess(
            cmd=[
                "bash",
                "-lc",
                [
                    "cd ",
                    inspire_hand_service_dir,
                    " && printf '%s\\n' '",
                    inspire_hand_sudo_password,
                    "' | sudo -S ./inspire_g1",
                ],
            ],
            name="inspire_g1_service",
            output="screen",
            condition=IfCondition(start_inspire_hand_service),
        ),

        # 可选：TCP JSON -> /g1_grasp/target_pose。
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

        # 可选：订阅 RealSense ROS2 图像/深度/内参，YOLO 检测后发布目标抓取位姿。
        Node(
            package="g1_grasp_perception",
            executable="yolo_grasp_node",
            name="yolo_grasp_perception",
            output="screen",
            condition=IfCondition(start_yolo_perception),
            parameters=[{
                "model_path": yolo_model_path,
                "target_class": yolo_target_class,
                "target_pose_topic": "/g1_grasp/target_pose",
                "color_topic": yolo_color_topic,
                "depth_topic": yolo_depth_topic,
                "camera_info_topic": yolo_camera_info_topic,
                "save_debug_path": yolo_debug_path,
                "run_once": True,
                "publish_target": True,
            }],
        ),

        # PyRoki IK service bridge：ROS2 service 在系统 Python3.8 中，PyRoki worker 在 conda Python3.10 中。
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

        # C++ motion 节点：接收目标位姿，调用 IK，生成轨迹，填充 Unitree LowCmd。
        Node(
            package="g1_grasp_motion",
            executable="dual_arm_motion_node",
            name="dual_arm_motion",
            output="screen",
            parameters=[{
                "dry_run": dry_run,
                "enable_lowcmd": enable_lowcmd,
                "active_arm": active_arm,
                "ik_backend": ik_backend,
                "urdf_path": urdf_path,
                "target_pose_topic": "/g1_grasp/target_pose",
                "ik_service_name": "/g1_grasp/solve_ik",
                "ik_service_wait_timeout_sec": 5.0,
                "use_pyroki_for_grasp": use_pyroki_for_grasp,
                "pregrasp_grasp_wait_sec": pregrasp_grasp_wait_sec,
                "lowcmd_topic": lowcmd_topic,
                "lowstate_topic": lowstate_topic,
            }],
        ),
    ])
