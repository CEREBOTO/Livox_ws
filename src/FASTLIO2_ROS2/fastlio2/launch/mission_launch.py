"""Launch localization/Nav2 and terminal-controlled waypoint navigation.

Usage:
  ros2 launch fastlio2 mission_launch.py

Controls in the launch terminal:
  RECORDING: Enter records the current robot pose; Space finishes recording.
  READY:     Enter sends the next recorded pose to NavigateToPose.
  After each successful waypoint, optionally runs openarm bimanual_demo
  (requires openarm_bringup already running separately).


 terminal 1:
 source /opt/ros/$ROS_DISTRO/setup.bash
 source ~/Livox_ws/install/setup.bash
 ros2 launch openarm_bringup openarm.bimanual.launch.py \
 use_fake_hardware:=false \
 use_rviz:=false \
 right_can_interface:=can1 \
 left_can_interface:=can2

 terminal 2:
 ros2 launch fastlio2 mission_launch.py \
 enable_arm_demo:=true
 
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    home = os.path.expanduser("~")
    default_map = os.path.join(home, "Livox_ws", "9th_map.yaml")

    map_arg = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Absolute path to the map YAML",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz2 with the localization configuration",
    )
    enable_arm_demo_arg = DeclareLaunchArgument(
        "enable_arm_demo",
        default_value="true",
        description=(
            "After each reached waypoint, run openarm_bringup bimanual_demo.py"
        ),
    )

    pkg_share = FindPackageShare("fastlio2")
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, "launch", "localization_launch.py"])
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )

    interactive_mission = Node(
        package="fastlio2",
        executable="interactive_waypoint_mission.py",
        name="interactive_waypoint_mission",
        output="screen",
        parameters=[{
            "global_frame": "map",
            "robot_frame": "base_link",
            "action_name": "/navigate_to_pose",
            "enable_arm_demo": LaunchConfiguration("enable_arm_demo"),
        }],
    )

    return LaunchDescription([
        map_arg,
        use_rviz_arg,
        enable_arm_demo_arg,
        localization_launch,
        interactive_mission,
    ])
