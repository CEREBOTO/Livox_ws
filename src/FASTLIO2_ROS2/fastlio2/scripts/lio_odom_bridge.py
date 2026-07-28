#!/usr/bin/env python3
"""里程计消息 → 平面 /odom + TF odom→base_link→body。"""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster


def _quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def _angle_diff(a: float, b: float) -> float:
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


class LioOdomBridge(Node):
    def __init__(self):
        super().__init__("lio_odom_bridge")

        self.declare_parameter("lio_odom_topic", "/fastlio2/lio_odom")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("input_pose_is_body", True)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("body_frame", "body")
        # base_link → body（雷达/IMU）外参，与原先轮速 TF 一致
        self.declare_parameter("body_x", 0.18)
        self.declare_parameter("body_y", 0.0)
        self.declare_parameter("body_z", 0.08)

        lio_topic = self.get_parameter("lio_odom_topic").value
        odom_topic = self.get_parameter("odom_topic").value
        self._odom_frame = self.get_parameter("odom_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._body_frame = self.get_parameter("body_frame").value
        self._input_pose_is_body = bool(
            self.get_parameter("input_pose_is_body").value
        )
        self._bx = float(self.get_parameter("body_x").value)
        self._by = float(self.get_parameter("body_y").value)
        self._bz = float(self.get_parameter("body_z").value)

        self._br = TransformBroadcaster(self)
        self._pub = self.create_publisher(Odometry, odom_topic, 10)
        # 必须有订阅者，lio_node 才会发布 lio_odom
        self._sub = self.create_subscription(Odometry, lio_topic, self._cb, 50)

        self._last_yaw = None
        self._last_stamp = None

        self.get_logger().info(
            f"2D odom bridge: {lio_topic} → {odom_topic} / "
            f"TF {self._odom_frame}→{self._base_frame}→{self._body_frame} "
            f"(input={'body' if self._input_pose_is_body else 'base_link'}, "
            f"body offset [{self._bx:.3f}, {self._by:.3f}, {self._bz:.3f}])"
        )

    def _cb(self, msg: Odometry):
        x_b = float(msg.pose.pose.position.x)
        y_b = float(msg.pose.pose.position.y)
        yaw_b = _quat_to_yaw(msg.pose.pose.orientation)

        if self._input_pose_is_body:
            # LIO 输入是 body 位姿，需要扣除 base_link→body 的平移外参。
            c = math.cos(yaw_b)
            s = math.sin(yaw_b)
            x_base = x_b - c * self._bx + s * self._by
            y_base = y_b - s * self._bx - c * self._by
        else:
            # 轮速里程计输入本身就是 base_link 位姿。
            x_base = x_b
            y_base = y_b
        yaw_base = yaw_b
        q_base = _yaw_to_quat(yaw_base)

        stamp = msg.header.stamp

        # LIO 没有 angular twist 时由 yaw 求导；轮速输入直接使用底盘反馈。
        wz = float(msg.twist.twist.angular.z)
        t_sec = stamp.sec + stamp.nanosec * 1e-9
        if (
            self._input_pose_is_body
            and self._last_yaw is not None
            and self._last_stamp is not None
        ):
            dt = t_sec - self._last_stamp
            if dt > 1e-4:
                wz = _angle_diff(yaw_b, self._last_yaw) / dt
        self._last_yaw = yaw_b
        self._last_stamp = t_sec

        # body-frame planar twist from LIO (already body frame)
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = x_base
        odom.pose.pose.position.y = y_base
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q_base
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self._pub.publish(odom)

        t_ob = TransformStamped()
        t_ob.header.stamp = stamp
        t_ob.header.frame_id = self._odom_frame
        t_ob.child_frame_id = self._base_frame
        t_ob.transform.translation.x = x_base
        t_ob.transform.translation.y = y_base
        t_ob.transform.translation.z = 0.0
        t_ob.transform.rotation = q_base

        t_bb = TransformStamped()
        t_bb.header.stamp = stamp
        t_bb.header.frame_id = self._base_frame
        t_bb.child_frame_id = self._body_frame
        t_bb.transform.translation.x = self._bx
        t_bb.transform.translation.y = self._by
        t_bb.transform.translation.z = self._bz
        t_bb.transform.rotation.w = 1.0

        self._br.sendTransform([t_ob, t_bb])


def main():
    rclpy.init()
    node = LioOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
