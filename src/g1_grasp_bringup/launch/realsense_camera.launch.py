from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 这里不直接写 RealSense 驱动节点，而是 include 官方 realsense2_camera 的 rs_launch.py。
    # 好处是后续驱动包升级时，参数和节点内部逻辑仍跟随官方包。
    camera_name = LaunchConfiguration("camera_name")
    serial_no = LaunchConfiguration("serial_no")
    color_width = LaunchConfiguration("color_width")
    color_height = LaunchConfiguration("color_height")
    color_fps = LaunchConfiguration("color_fps")
    depth_width = LaunchConfiguration("depth_width")
    depth_height = LaunchConfiguration("depth_height")
    depth_fps = LaunchConfiguration("depth_fps")
    enable_color = LaunchConfiguration("enable_color")
    enable_depth = LaunchConfiguration("enable_depth")
    enable_infra = LaunchConfiguration("enable_infra")
    enable_gyro = LaunchConfiguration("enable_gyro")
    enable_accel = LaunchConfiguration("enable_accel")
    enable_sync = LaunchConfiguration("enable_sync")
    align_depth = LaunchConfiguration("align_depth")
    pointcloud_enable = LaunchConfiguration("pointcloud_enable")

    realsense_launch = PathJoinSubstitution([
        FindPackageShare("realsense2_camera"),
        "launch",
        "rs_launch.py",
    ])

    return LaunchDescription([
        # camera_name 会影响最终话题前缀，默认会得到 /camera/color/image_raw 等话题。
        DeclareLaunchArgument("camera_name", default_value="camera"),

        # serial_no 留空表示自动选择第一台 RealSense；多相机时可以传具体序列号。
        DeclareLaunchArgument("serial_no", default_value=""),

        # D435i 常用测试分辨率。需要更高质量时可改成 848x480 或 1280x720。
        DeclareLaunchArgument("color_width", default_value="640"),
        DeclareLaunchArgument("color_height", default_value="480"),
        DeclareLaunchArgument("color_fps", default_value="15.0"),
        DeclareLaunchArgument("depth_width", default_value="640"),
        DeclareLaunchArgument("depth_height", default_value="480"),
        DeclareLaunchArgument("depth_fps", default_value="15.0"),

        # 默认只开彩色、深度和深度对齐；红外/IMU/点云按需打开。
        DeclareLaunchArgument("enable_color", default_value="true"),
        DeclareLaunchArgument("enable_depth", default_value="true"),
        DeclareLaunchArgument("enable_infra", default_value="false"),
        DeclareLaunchArgument("enable_gyro", default_value="false"),
        DeclareLaunchArgument("enable_accel", default_value="false"),
        DeclareLaunchArgument("enable_sync", default_value="true"),
        DeclareLaunchArgument("align_depth", default_value="true"),
        DeclareLaunchArgument("pointcloud_enable", default_value="false"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(realsense_launch),
            launch_arguments={
                "camera_name": camera_name,
                "serial_no": serial_no,
                "enable_color": enable_color,
                "enable_depth": enable_depth,
                "enable_infra1": enable_infra,
                "enable_infra2": enable_infra,
                "enable_gyro": enable_gyro,
                "enable_accel": enable_accel,
                "enable_sync": enable_sync,
                "align_depth.enable": align_depth,
                "pointcloud.enable": pointcloud_enable,
                "rgb_camera.profile": [color_width, "x", color_height, "x", color_fps],
                "depth_module.profile": [depth_width, "x", depth_height, "x", depth_fps],
            }.items(),
        ),
    ])
