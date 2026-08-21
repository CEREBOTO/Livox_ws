#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class BimanualDemo(Node):
    def __init__(self):
        super().__init__("bimanual_demo")

        self.left_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/left_joint_trajectory_controller/follow_joint_trajectory",
        )
        self.right_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/right_joint_trajectory_controller/follow_joint_trajectory",
        )

        self.left_joints = [
            "openarm_left_joint1",
            "openarm_left_joint2",
            "openarm_left_joint3",
            "openarm_left_joint4",
            "openarm_left_joint5",
            "openarm_left_joint6",
            "openarm_left_joint7",
        ]
        self.right_joints = [
            "openarm_right_joint1",
            "openarm_right_joint2",
            "openarm_right_joint3",
            "openarm_right_joint4",
            "openarm_right_joint5",
            "openarm_right_joint6",
            "openarm_right_joint7",
        ]

    @staticmethod
    def make_goal(joint_names, trajectory):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names

        for positions, seconds in trajectory:
            point = JointTrajectoryPoint()
            point.positions = positions
            point.time_from_start.sec = seconds
            goal.trajectory.points.append(point)

        return goal

    def run(self):
        self.get_logger().info("Waiting for both arm controllers...")

        if not self.left_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Left arm action server is unavailable")
            return False
        if not self.right_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Right arm action server is unavailable")
            return False

        # Start with fake hardware. Verify these joint angles and limits before
        # using the same example with real hardware.
        left_trajectory = [
            ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 1),   # home
            ([0.0, 0.0, 0.0, 0.8, 0.0, 0.0, 0.0], 4),   # 小臂抬起（j4 ≈ 46°）
            ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 7),   # 归位
        ]
        right_trajectory = [
            ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 1),
            ([0.0, 0.0, 0.0, 0.8, 0.0, 0.0, 0.0], 4),
            ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 7),
        ]

        left_goal = self.make_goal(self.left_joints, left_trajectory)
        right_goal = self.make_goal(self.right_joints, right_trajectory)

        self.get_logger().info("Sending trajectories to both arms...")
        left_future = self.left_client.send_goal_async(left_goal)
        right_future = self.right_client.send_goal_async(right_goal)

        rclpy.spin_until_future_complete(self, left_future)
        rclpy.spin_until_future_complete(self, right_future)

        left_handle = left_future.result()
        right_handle = right_future.result()
        if left_handle is None or right_handle is None:
            self.get_logger().error("A controller rejected the trajectory")
            return False

        if not left_handle.accepted or not right_handle.accepted:
            self.get_logger().error("A controller rejected the trajectory")
            return False

        self.get_logger().info("Both trajectories accepted")
        left_result = left_handle.get_result_async()
        right_result = right_handle.get_result_async()

        rclpy.spin_until_future_complete(self, left_result)
        rclpy.spin_until_future_complete(self, right_result)

        left_status = left_result.result().status
        right_status = right_result.result().status
        success = left_status == 4 and right_status == 4

        if success:
            self.get_logger().info("Bimanual motion completed")
        else:
            self.get_logger().error(
                f"Motion failed: left status={left_status}, "
                f"right status={right_status}"
            )
        return success


def main():
    rclpy.init()
    node = BimanualDemo()
    success = node.run()
    node.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
