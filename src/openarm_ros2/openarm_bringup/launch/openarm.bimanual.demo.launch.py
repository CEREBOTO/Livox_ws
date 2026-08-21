# Copyright 2025 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch bimanual OpenArm and auto-run the demo trajectory.

Usage:
  ros2 launch openarm_bringup openarm.bimanual.demo.launch.py

Real hardware (RViz off by default):
  ros2 launch openarm_bringup openarm.bimanual.demo.launch.py \\
    use_fake_hardware:=false \\
    right_can_interface:=can0 \\
    left_can_interface:=can1

With RViz:
  ros2 launch openarm_bringup openarm.bimanual.demo.launch.py use_rviz:=true

Fake hardware:
  ros2 launch openarm_bringup openarm.bimanual.demo.launch.py \\
    use_fake_hardware:=true
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit


def generate_launch_description():
    pkg_share = FindPackageShare("openarm_bringup")

    use_fake_hardware = DeclareLaunchArgument(
        "use_fake_hardware",
        default_value="false",
        description="Use fake hardware instead of real hardware.",
    )
    right_can_interface = DeclareLaunchArgument(
        "right_can_interface",
        default_value="can0",
        description="CAN interface for the right arm.",
    )
    left_can_interface = DeclareLaunchArgument(
        "left_can_interface",
        default_value="can1",
        description="CAN interface for the left arm.",
    )
    robot_controller = DeclareLaunchArgument(
        "robot_controller",
        default_value="joint_trajectory_controller",
        choices=["forward_position_controller", "joint_trajectory_controller"],
        description="Robot controller to start.",
    )
    run_demo = DeclareLaunchArgument(
        "run_demo",
        default_value="true",
        description="Automatically run bimanual_demo after controllers start.",
    )
    demo_delay = DeclareLaunchArgument(
        "demo_delay",
        default_value="5.0",
        description="Seconds to wait before starting the demo node.",
    )
    use_rviz = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz2. Default false for real-hardware demo.",
    )

    bimanual_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, "launch", "openarm.bimanual.launch.py"])
        ),
        launch_arguments={
            "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
            "right_can_interface": LaunchConfiguration("right_can_interface"),
            "left_can_interface": LaunchConfiguration("left_can_interface"),
            "robot_controller": LaunchConfiguration("robot_controller"),
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )

    demo_node = Node(
        package="openarm_bringup",
        executable="bimanual_demo.py",
        name="bimanual_demo",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_demo")),
    )

    delayed_demo = TimerAction(
        period=LaunchConfiguration("demo_delay"),
        actions=[demo_node],
        condition=IfCondition(LaunchConfiguration("run_demo")),
    )

    shutdown_after_demo = RegisterEventHandler(
        OnProcessExit(
            target_action=demo_node,
            on_exit=[
                Shutdown(reason="bimanual_demo finished"),
            ],
        ),
        condition=IfCondition(LaunchConfiguration("run_demo")),
    )

    return LaunchDescription([
        use_fake_hardware,
        right_can_interface,
        left_can_interface,
        robot_controller,
        run_demo,
        demo_delay,
        use_rviz,
        bimanual_launch,
        delayed_demo,
        shutdown_after_demo,
    ])
