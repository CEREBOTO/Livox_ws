#!/usr/bin/env python3
"""Record current robot poses and dispatch them one-by-one from the terminal."""

import atexit
from enum import Enum, auto
import math
import os
import select
import subprocess
import termios
import threading
import tty
from typing import List, Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class MissionState(Enum):
    RECORDING = auto()
    READY = auto()
    SENDING = auto()
    NAVIGATING = auto()
    ARM_RUNNING = auto()


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Return planar yaw from quaternion components."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class InteractiveWaypointMission(Node):
    def __init__(self) -> None:
        super().__init__("interactive_waypoint_mission")

        self.declare_parameter("global_frame", "map")
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("action_name", "/navigate_to_pose")
        self.declare_parameter("tf_timeout", 0.2)
        self.declare_parameter("enable_arm_demo", True)
        self.declare_parameter(
            "arm_demo_cmd",
            ["ros2", "run", "openarm_bringup", "bimanual_demo.py"],
        )

        self._global_frame = str(self.get_parameter("global_frame").value)
        self._robot_frame = str(self.get_parameter("robot_frame").value)
        action_name = str(self.get_parameter("action_name").value)
        self._tf_timeout = max(
            0.0, float(self.get_parameter("tf_timeout").value)
        )
        enable_arm_demo = self.get_parameter("enable_arm_demo").value
        if isinstance(enable_arm_demo, str):
            self._enable_arm_demo = enable_arm_demo.strip().lower() in (
                "1", "true", "yes", "on",
            )
        else:
            self._enable_arm_demo = bool(enable_arm_demo)
        arm_demo_cmd = self.get_parameter("arm_demo_cmd").value
        self._arm_demo_cmd = [str(part) for part in arm_demo_cmd]
        if not self._arm_demo_cmd:
            self._arm_demo_cmd = [
                "ros2", "run", "openarm_bringup", "bimanual_demo.py",
            ]

        self._state = MissionState.RECORDING
        self._waypoints: List[PoseStamped] = []
        self._next_index = 0
        self._goal_handle: Optional[ClientGoalHandle] = None
        self._arm_thread: Optional[threading.Thread] = None
        self._arm_finish_ok: Optional[bool] = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._action_client = ActionClient(self, NavigateToPose, action_name)

        self._tty_fd: Optional[int] = None
        self._terminal_settings = None
        self._open_terminal()
        atexit.register(self._restore_terminal)
        self.create_timer(0.05, self._poll_keyboard)

        self.get_logger().info(
            "RECORDING: drive the robot to each target and press Enter to "
            "record its current map pose"
        )
        self.get_logger().info(
            "Press Space after all targets are recorded; Ctrl-C exits"
        )
        if self._enable_arm_demo:
            self.get_logger().info(
                "Arm demo enabled after each waypoint: "
                + " ".join(self._arm_demo_cmd)
            )

    def _open_terminal(self) -> None:
        try:
            self._tty_fd = os.open(
                "/dev/tty", os.O_RDONLY | os.O_NONBLOCK
            )
            self._terminal_settings = termios.tcgetattr(self._tty_fd)
            tty.setcbreak(self._tty_fd)
        except (OSError, termios.error) as exc:
            self._restore_terminal()
            raise RuntimeError(
                "Cannot access an interactive terminal through /dev/tty"
            ) from exc

    def _restore_terminal(self) -> None:
        if self._tty_fd is None:
            return
        if self._terminal_settings is not None:
            try:
                termios.tcsetattr(
                    self._tty_fd, termios.TCSADRAIN, self._terminal_settings
                )
            except (OSError, termios.error):
                pass
        try:
            os.close(self._tty_fd)
        except OSError:
            pass
        self._tty_fd = None
        self._terminal_settings = None

    def _poll_keyboard(self) -> None:
        self._maybe_finish_arm_demo()
        if self._tty_fd is None:
            return
        try:
            readable, _, _ = select.select([self._tty_fd], [], [], 0.0)
            if not readable:
                return
            key = os.read(self._tty_fd, 1)
        except OSError as exc:
            self.get_logger().error(f"Terminal input failed: {exc}")
            self._restore_terminal()
            return

        if key in (b"\r", b"\n"):
            self._on_enter()
        elif key == b" ":
            self._on_space()

    def _on_enter(self) -> None:
        if self._state == MissionState.RECORDING:
            self._record_current_pose()
        elif self._state == MissionState.READY:
            self._send_next_goal()
        elif self._state in (
            MissionState.SENDING,
            MissionState.NAVIGATING,
        ):
            self.get_logger().warning(
                "A navigation goal is still active; Enter ignored"
            )
        elif self._state == MissionState.ARM_RUNNING:
            self.get_logger().warning("Arm demo is running; Enter ignored")

    def _on_space(self) -> None:
        if self._state != MissionState.RECORDING:
            return
        if not self._waypoints:
            self.get_logger().warning(
                "No waypoint recorded; press Enter at least once first"
            )
            return

        self._state = MissionState.READY
        self.get_logger().info(
            f"Recording finished with {len(self._waypoints)} waypoints"
        )
        self.get_logger().info(
            "READY: press Enter to navigate to waypoint 1"
        )

    def _record_current_pose(self) -> None:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._global_frame,
                self._robot_frame,
                Time(),
                timeout=Duration(seconds=self._tf_timeout),
            )
        except TransformException as exc:
            self.get_logger().error(
                f"Cannot record pose: {self._global_frame} -> "
                f"{self._robot_frame} TF unavailable: {exc}"
            )
            return

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        values = (
            translation.x,
            translation.y,
            translation.z,
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error("Cannot record a non-finite robot pose")
            return

        pose = PoseStamped()
        pose.header.frame_id = self._global_frame
        pose.pose.position.x = translation.x
        pose.pose.position.y = translation.y
        pose.pose.position.z = translation.z
        pose.pose.orientation = rotation
        self._waypoints.append(pose)

        yaw = quaternion_to_yaw(
            rotation.x, rotation.y, rotation.z, rotation.w
        )
        self.get_logger().info(
            f"Recorded waypoint {len(self._waypoints)}: "
            f"x={translation.x:.3f}, y={translation.y:.3f}, yaw={yaw:.3f}"
        )

    def _send_next_goal(self) -> None:
        if not self._action_client.server_is_ready():
            self.get_logger().warning(
                "Nav2 /navigate_to_pose is not ready; try Enter again"
            )
            return

        waypoint = self._waypoints[self._next_index]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = waypoint.header.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = waypoint.pose

        self._state = MissionState.SENDING
        self.get_logger().info(
            f"Sending waypoint {self._next_index + 1}/"
            f"{len(self._waypoints)}"
        )
        future = self._action_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future: Future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Failed to send waypoint: {exc}")
            self._state = MissionState.READY
            return

        if not goal_handle.accepted:
            self.get_logger().error(
                "Nav2 rejected the waypoint; press Enter to retry"
            )
            self._state = MissionState.READY
            return

        self._goal_handle = goal_handle
        self._state = MissionState.NAVIGATING
        self.get_logger().info("Waypoint accepted; navigation in progress")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _reset_for_new_recording(self) -> None:
        self._waypoints.clear()
        self._next_index = 0
        self._goal_handle = None
        self._state = MissionState.RECORDING
        self.get_logger().info(
            "All recorded waypoints are complete; starting a new recording round"
        )
        self.get_logger().info(
            "RECORDING: drive the robot to each target and press Enter to record"
        )
        self.get_logger().info(
            "Press Space after all targets are recorded"
        )

    def _on_result(self, future: Future) -> None:
        self._goal_handle = None
        try:
            wrapped_result = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"Navigation failed: {exc}; press Enter to retry"
            )
            self._state = MissionState.READY
            return

        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f"Waypoint {self._next_index + 1} ended with status "
                f"{wrapped_result.status}; press Enter to retry"
            )
            self._state = MissionState.READY
            return

        reached_number = self._next_index + 1
        self._next_index += 1
        self.get_logger().info(f"Reached waypoint {reached_number}")

        if self._enable_arm_demo:
            self._start_arm_demo()
            return
            
        self._advance_after_waypoint()

    def _advance_after_waypoint(self) -> None:
        if self._next_index >= len(self._waypoints):
            self._reset_for_new_recording()
            return
        self._state = MissionState.READY
        self.get_logger().info(
            f"Press Enter to navigate to waypoint {self._next_index + 1}"
        )

    def _start_arm_demo(self) -> None:
        if self._arm_thread is not None and self._arm_thread.is_alive():
            self.get_logger().warning("Arm demo already running")
            return

        self._state = MissionState.ARM_RUNNING
        self._arm_finish_ok = None
        self.get_logger().info("Starting arm demo after waypoint...")
        self._arm_thread = threading.Thread(
            target=self._arm_demo_worker,
            name="arm_demo_worker",
            daemon=True,
        )
        self._arm_thread.start()

    def _arm_demo_worker(self) -> None:
        try:
            completed = subprocess.run(
                self._arm_demo_cmd,
                check=False,
            )
            ok = completed.returncode == 0
        except Exception as exc:
            self.get_logger().error(f"Arm demo failed to start: {exc}")
            ok = False
        self._arm_finish_ok = ok

    def _maybe_finish_arm_demo(self) -> None:
        if self._arm_finish_ok is None:
            return
        if self._state != MissionState.ARM_RUNNING:
            self._arm_finish_ok = None
            return
        ok = self._arm_finish_ok
        self._arm_finish_ok = None
        self._on_arm_demo_finished(ok)

    def _on_arm_demo_finished(self, ok: bool) -> None:
        if ok:
            self.get_logger().info("Arm demo completed")
        else:
            self.get_logger().error(
                "Arm demo failed; continuing mission"
            )
        self._arm_thread = None
        self._advance_after_waypoint()

    def destroy_node(self) -> bool:
        self._restore_terminal()
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._action_client.destroy()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = InteractiveWaypointMission()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError) as exc:
        if isinstance(exc, RuntimeError):
            print(f"interactive_waypoint_mission: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
