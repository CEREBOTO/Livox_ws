#!/usr/bin/env python3
"""
从底盘 /odom 广播 odom → base_link → body TF。

以固定频率用 now() 时间戳发布，保证 TF cache 新鲜。
FAST-LIO2 只用于点云→/scan，其 lidar→body TF 由 launch 重映射到私有话题。
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTFBroadcaster(Node):
    def __init__(self):
        super().__init__("odom_tf_broadcaster")

        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("body_frame", "body")
        self.declare_parameter("body_x", 0.18)
        self.declare_parameter("body_y", 0.0)
        self.declare_parameter("body_z", 0.08)
        self.declare_parameter("publish_hz", 50.0)

        odom_topic = self.get_parameter("odom_topic").value
        self._odom_frame = self.get_parameter("odom_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._body_frame = self.get_parameter("body_frame").value
        self._bx = float(self.get_parameter("body_x").value)
        self._by = float(self.get_parameter("body_y").value)
        self._bz = float(self.get_parameter("body_z").value)
        hz = float(self.get_parameter("publish_hz").value)

        self._sub = self.create_subscription(Odometry, odom_topic, self._cb, 10)
        self._br = TransformBroadcaster(self)
        self._last_odom = None

        period = 1.0 / hz if hz > 0 else 0.02
        self.create_timer(period, self._tick)
        self.get_logger().info(
            f"Wheel odom TF: {odom_topic} → "
            f"{self._odom_frame}→{self._base_frame}→{self._body_frame}"
        )

    def _cb(self, msg: Odometry):
        self._last_odom = msg

    def _tick(self):
        now = self.get_clock().now().to_msg()

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = self._odom_frame
        t.child_frame_id = self._base_frame

        if self._last_odom is not None:
            t.transform.translation.x = self._last_odom.pose.pose.position.x
            t.transform.translation.y = self._last_odom.pose.pose.position.y
            t.transform.translation.z = self._last_odom.pose.pose.position.z
            t.transform.rotation = self._last_odom.pose.pose.orientation
        else:
            t.transform.rotation.w = 1.0

        t2 = TransformStamped()
        t2.header.stamp = now
        t2.header.frame_id = self._base_frame
        t2.child_frame_id = self._body_frame
        t2.transform.translation.x = self._bx
        t2.transform.translation.y = self._by
        t2.transform.translation.z = self._bz
        t2.transform.rotation.w = 1.0

        self._br.sendTransform([t, t2])


def main():
    rclpy.init()
    node = OdomTFBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
