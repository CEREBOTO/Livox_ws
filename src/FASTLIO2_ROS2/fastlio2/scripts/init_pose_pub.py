#!/usr/bin/env python3
"""首个有效里程计到达后发送一次 initialpose。"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry


class InitPosePub(Node):
    def __init__(self):
        super().__init__("init_pose_pub")
        self._pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self._sent = False
        self._armed = False
        self._odom_stamp = None
        self._timer = None
        self._sub = self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.get_logger().info("Waiting for first /odom before sending /initialpose")

    def _on_odom(self, msg):
        if self._sent or self._armed:
            return
        # 固定首帧里程计时间，再等待 TF buffer 收到这一帧；使用 now() 或持续追最新
        # 都可能比 AMCL 的 TF buffer 快几十毫秒，造成向未来外推失败。
        self._odom_stamp = msg.header.stamp
        self._armed = True
        # 轮速 odom 启动很早；等待 Nav2 lifecycle 将 AMCL 激活后再发送，避免消息丢失。
        self._timer = self.create_timer(4.0, self._send)

    def _send(self):
        if self._sent:
            return
        self._sent = True
        if self._timer is not None:
            self._timer.cancel()
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self._odom_stamp
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance = [0.0] * 36
        m.pose.covariance[0] = 0.09
        m.pose.covariance[7] = 0.09
        m.pose.covariance[35] = 0.030461741978670857
        self._pub.publish(m)
        self.get_logger().info("Sent /initialpose (0,0,0) after /odom became available")


def main():
    rclpy.init()
    n = InitPosePub()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
