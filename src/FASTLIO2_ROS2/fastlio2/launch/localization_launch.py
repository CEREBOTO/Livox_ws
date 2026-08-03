"""
一键导航 Launch 文件

工作流:
  底盘 CAN → /wheel_odom → wheel_odom_bridge → /odom + TF odom→base_link→body
  Livox → FAST-LIO2 body_cloud → /scan → AMCL（定位校正；map→odom 由 map_tf_bootstrap 平滑发布）
  FAST-LIO2 仅负责点云去畸变与 LaserScan，不再作为导航里程计
  Nav2 → /cmd_vel → cmd_vel_bridge → 底盘

用法:
    ros2 launch fastlio2 localization_launch.py
    ros2 launch fastlio2 localization_launch.py map:=/home/xxx/map.yaml
    ros2 launch fastlio2 localization_launch.py use_rviz:=false
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    home = os.path.expanduser("~")
    default_map = os.path.join(home, "Livox_ws", "9th_map.yaml")

    map_arg = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Absolute path to map YAML for map_server",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz2 with navigation display",
    )

    pkg_share = PathJoinSubstitution([FindPackageShare("fastlio2")])
    nav2_params = PathJoinSubstitution([pkg_share, "config", "nav2_params.yaml"])
    rviz_config = PathJoinSubstitution([pkg_share, "rviz", "localization.rviz"])
    lio_config = PathJoinSubstitution([pkg_share, "config", "lio.yaml"])
    livox_config = PathJoinSubstitution(
        [FindPackageShare("livox_ros_driver2"), "config", "MID360s_config.json"]
    )

    livox_driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        parameters=[{
            "xfer_format": 1,
            "multi_topic": 0,
            "data_src": 0,
            "publish_freq": 5.0,
            "output_data_type": 0,
            "frame_id": "livox_frame",
            "lvx_file_path": "/home/livox/livox_test.lvx",
            "user_config_path": livox_config,
            "cmdline_input_bd_code": "livox0000000001",
        }],
    )

    # LIO 的 lidar→body TF 重映射到私有话题，避免与 wheel_odom_bridge 抢 body 父节点
    lio_node = Node(
        package="fastlio2",
        namespace="fastlio2",
        executable="lio_node",
        name="lio_node",
        output="screen",
        remappings=[("/tf", "/fastlio2/lio_tf")],
        parameters=[{"config_path": lio_config}],
    )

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
            "min_height": -0.3,
            "max_height": 1.5,
            "angle_min": -3.14159,
            "angle_max": 3.14159,
            "angle_increment": 0.00873,
            "range_min": 0.3,
            "range_max": 20.0,
            "scan_time": 0.2,
            "target_frame": "body",
        }],
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": LaunchConfiguration("map"),
            "use_sim_time": False,
        }],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "base_frame_id": "base_link",
            "odom_frame_id": "odom",
            "global_frame_id": "map",
            "scan_topic": "/scan",
            "laser_max_range": 20.0,
            "laser_min_range": 0.3,
            "laser_model_type": "likelihood_field_prob",
            "laser_likelihood_max_dist": 2.0,
            "do_beamskip": True,
            "beam_skip_distance": 0.5,
            "beam_skip_threshold": 0.3,
            "beam_skip_error_threshold": 0.9,
            "max_beams": 90,
            "max_particles": 2000,
            "min_particles": 500,
            "update_min_d": 0.20,
            "update_min_a": 0.10,
            "resample_interval": 2,
            "transform_tolerance": 1.0,
            "recovery_alpha_slow": 0.0,
            "recovery_alpha_fast": 0.0,
            "robot_model_type": "nav2_amcl::DifferentialMotionModel",
            "alpha1": 0.05,
            "alpha2": 0.05,
            "alpha3": 0.10,
            "alpha4": 0.05,
            "alpha5": 0.05,
            "sigma_hit": 0.25,
            "z_hit": 0.7,
            "z_rand": 0.2,
            "z_max": 0.05,
            "z_short": 0.05,
            # map→odom 由 map_tf_bootstrap 平滑发布
            "tf_broadcast": False,
            "always_reset_initial_pose": False,
            "set_initial_pose": False,
            "initial_pose.x": 0.0,
            "initial_pose.y": 0.0,
            "initial_pose.z": 0.0,
            "initial_pose.yaw": 0.0,
        }],
    )

    can_control = Node(
        package="can_control",
        executable="can_control_node",
        name="can_control_node",
        output="screen",
        parameters=[PathJoinSubstitution(
            [FindPackageShare("can_control"), "params", "cfg.yaml"]
        )],
        remappings=[("odom", "/wheel_odom")],
    )

    wheel_odom_bridge = Node(
        package="fastlio2",
        executable="lio_odom_bridge.py",
        name="wheel_odom_bridge",
        output="screen",
        parameters=[{
            "lio_odom_topic": "/wheel_odom",
            "odom_topic": "/odom",
            "input_pose_is_body": False,
            "body_x": 0.18,
            "body_y": 0.0,
            "body_z": 0.08,
        }],
    )

    cmd_vel_bridge = Node(
        package="fastlio2",
        executable="cmd_vel_bridge.py",
        name="cmd_vel_bridge",
        output="screen",
        parameters=[{
            "max_linear_x": 0.50,
            "max_angular_z": 0.35,
            "max_angular_deg": 18.0,
            "angular_deadband": 0.03,
            "max_angular_accel": 0.5,
            "angular_to_deg": True,
            "drive_gear": 6,
            "idle_gear": 6,
            "use_parking_gear_on_idle": False,
            "publish_hz": 50.0,
            "cmd_timeout": 1.0,
            # 纯旋转锁：线速度≈0 时等自旋 ramp 完成再放行线速度
            "rotate_first_angular_threshold": 0.05,   # rad/s，超过此角速度视为纯旋转
            "rotate_first_unlock_ratio": 0.95,        # 角速度 ramp 到目标该比例后解锁
            # 三段式恢复：旋转锁解除→停转回正(秒)→直行爬坡(秒)，0=跳过对应阶段
            "post_rotate_delay": 1.5,                 # 强制 ω→0 停转回正时长(秒)
            "post_rotate_v_ramp": 1.0,                # 回正后 v 从 0→目标线性爬坡时长(秒)
        }],
    )

    map_tf_bootstrap = Node(
        package="fastlio2",
        executable="map_tf_bootstrap.py",
        name="map_tf_bootstrap",
        output="screen",
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[nav2_params],
    )

    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[nav2_params],
        remappings=[("cmd_vel", "/cmd_vel")],
    )

    through_poses_bt = PathJoinSubstitution(
        [pkg_share, "config", "navigate_through_poses_w_replanning_time.xml"]
    )
    nav_to_pose_bt = PathJoinSubstitution(
        [pkg_share, "config", "navigate_to_pose_once.xml"]
    )
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[nav2_params, {
            "default_nav_to_pose_bt_xml": nav_to_pose_bt,
            "default_nav_through_poses_bt_xml": through_poses_bt,
        }],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        parameters=[{
            "autostart": True,
            "node_names": [
                "map_server",
                "amcl",
                "planner_server",
                "controller_server",
                "bt_navigator",
            ],
            "bond_timeout": 60.0,
        }],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_localization",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription([
        map_arg,
        use_rviz_arg,
        livox_driver,
        lio_node,
        pcl_to_scan,
        map_tf_bootstrap,
        map_server,
        amcl,
        planner_server,
        controller_server,
        bt_navigator,
        lifecycle_manager,
        can_control,
        wheel_odom_bridge,
        cmd_vel_bridge,
        rviz2,
    ])
