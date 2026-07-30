"""
一键建图 Launch 文件
工作流: FAST-LIO2 → /fastlio2/body_cloud → pointcloud_to_laserscan → /scan → slam_toolbox → /map

用法:
    Bag 回放建图:
        终端 1: ros2 launch livox_ros_driver2 msg_MID360s_launch.py
        终端 2: ros2 launch fastlio2 mapping_launch.py use_rviz:=true


    保存地图:
        ros2 run nav2_map_server map_saver_cli -f ~/Livox_ws/map_mid360s
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    bag_mode = DeclareLaunchArgument(
        "bag_mode", default_value="false",
        description="Set true when playing a rosbag (enables use_sim_time)"
    )
    use_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="false",
        description="Launch RViz2 for visualization"
    )

    pkg_share = PathJoinSubstitution([FindPackageShare("fastlio2")])
    lio_config = PathJoinSubstitution([pkg_share, "config", "mapping_lio.yaml"])
    slam_config = PathJoinSubstitution([pkg_share, "config", "mapping_params.yaml"])
    rviz_config = PathJoinSubstitution([pkg_share, "rviz", "mapping.rviz"])

    # 1. FAST-LIO2 里程计
    lio_node = Node(
        package="fastlio2",
        namespace="fastlio2",
        executable="lio_node",
        name="lio_node",
        output="screen",
        remappings=[
            ("tf", "/tf"),  # expose TF globally for slam_toolbox
        ],
        parameters=[{
            "config_path": lio_config,
            "use_sim_time": LaunchConfiguration("bag_mode"),
        }],
    )

    # 2. body_cloud → 2D LaserScan
    pcl_to_scan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[
            ("cloud_in", "/fastlio2/body_cloud"),
            ("scan", "/scan"),
        ],
        parameters=[{
            # 使用雷达附近的窄水平切片，减少桌椅、地面和高处结构叠投造成的假墙。
            "min_height": -0.15,
            "max_height": 0.60,
            "angle_min": -3.14159,
            "angle_max": 3.14159,
            "angle_increment": 0.00873,
            "range_min": 0.3,
            "range_max": 20.0,
            "scan_time": 0.2,
            "target_frame": "body",
            "use_sim_time": LaunchConfiguration("bag_mode"),
        }],
    )

    # 3. slam_toolbox 异步建图
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[
            slam_config,
            {"use_sim_time": LaunchConfiguration("bag_mode")},
        ],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_mapping",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription([
        bag_mode,
        use_rviz,
        lio_node,
        pcl_to_scan,
        slam_toolbox,
        rviz2,
    ])
