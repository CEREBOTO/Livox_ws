#!/usr/bin/env python3
"""持续广播平滑的 map→odom，避免 AMCL 离散校正让控制器突然猛转。"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped, Quaternion
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
import tf2_ros


def _yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def _quat_to_yaw(q: Quaternion) -> float:
    # yaw from quaternion (z,w dominant for planar)
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _angle_diff(target: float, current: float) -> float:
    return math.atan2(math.sin(target - current), math.cos(target - current))


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class MapTfBootstrap(Node):
    def __init__(self):
        super().__init__("map_tf_bootstrap")
        self.declare_parameter("publish_hz", 20.0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("smoothing_tau", 0.8)
        self.declare_parameter("max_translation_rate", 0.20)
        self.declare_parameter("max_yaw_rate", 0.30)
        self.declare_parameter("tf_lookup_timeout", 0.10)
        self.declare_parameter("max_amcl_translation_jump", 0.40)
        self.declare_parameter("max_amcl_yaw_jump", 0.35)
        self.declare_parameter("max_amcl_xy_variance", 0.25)
        self.declare_parameter("max_amcl_yaw_variance", 0.12)
        hz = float(self.get_parameter("publish_hz").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._tau = float(self.get_parameter("smoothing_tau").value)
        self._max_translation_rate = float(
            self.get_parameter("max_translation_rate").value
        )
        self._max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        self._tf_lookup_timeout = float(
            self.get_parameter("tf_lookup_timeout").value
        )
        self._max_amcl_translation_jump = float(
            self.get_parameter("max_amcl_translation_jump").value
        )
        self._max_amcl_yaw_jump = float(
            self.get_parameter("max_amcl_yaw_jump").value
        )
        self._max_amcl_xy_variance = float(
            self.get_parameter("max_amcl_xy_variance").value
        )
        self._max_amcl_yaw_variance = float(
            self.get_parameter("max_amcl_yaw_variance").value
        )

        self._br = TransformBroadcaster(self)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._tx = 0.0
        self._ty = 0.0
        self._tz = 0.0
        self._yaw = 0.0
        self._target_tx = 0.0
        self._target_ty = 0.0
        self._target_yaw = 0.0
        self._has_target = False
        self._reject_count = 0

        self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self._on_initialpose, 10
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, 10
        )

        period = 1.0 / hz if hz > 0 else 0.05
        self._period = period
        self.create_timer(period, self._tick)
        self.get_logger().info(
            f"Smoothing map→odom from AMCL (tau={self._tau:.2f}s, "
            f"max={self._max_translation_rate:.2f}m/s, "
            f"{self._max_yaw_rate:.2f}rad/s)"
        )

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped):
        self._update_target(msg, immediate=False)

    def _on_initialpose(self, msg: PoseWithCovarianceStamped):
        # 用户明确重定位时立即应用；后续 AMCL 自动校正再平滑跟随。
        self._update_target(msg, immediate=True)

    def _update_target(self, msg: PoseWithCovarianceStamped, immediate: bool):
        pose = msg.pose.pose
        mx, my = pose.position.x, pose.position.y
        myaw = _quat_to_yaw(pose.orientation)

        if not immediate:
            covariance = msg.pose.covariance
            xy_variance = max(float(covariance[0]), float(covariance[7]))
            yaw_variance = float(covariance[35])
            if (
                xy_variance > self._max_amcl_xy_variance
                or yaw_variance > self._max_amcl_yaw_variance
            ):
                self._log_rejection(
                    f"AMCL covariance too large "
                    f"(xy_var={xy_variance:.3f}, yaw_var={yaw_variance:.3f})"
                )
                return

        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            self._log_rejection("pose has zero timestamp")
            return

        try:
            # AMCL 增量校正时必须用位姿对应的时刻，避免不同时刻的 map→base 与
            # odom→base 相减制造错误的 map→odom 跳变。
            # /initialpose 由 RViz/Ctrl 以 now() 发布，TF 缓存里几乎不可能找到
            # 精确匹配的 odom→base，因此使用 latest 回退。
            lookup_time = rclpy.time.Time() if immediate else stamp
            tf = self._tf_buffer.lookup_transform(
                "odom",
                self._base_frame,
                lookup_time,
                timeout=Duration(seconds=self._tf_lookup_timeout),
            )
            ox = tf.transform.translation.x
            oy = tf.transform.translation.y
            oyaw = _quat_to_yaw(tf.transform.rotation)
        except tf2_ros.TransformException as ex:
            # 不能用单位变换继续计算，否则一次短暂 TF 缺失就会污染 map→odom。
            self._log_rejection(
                f"odom→{self._base_frame} unavailable at pose timestamp ({ex})"
            )
            return

        yaw_mo = myaw - oyaw
        c, s = math.cos(yaw_mo), math.sin(yaw_mo)
        candidate_tx = mx - (c * ox - s * oy)
        candidate_ty = my - (s * ox + c * oy)
        candidate_yaw = yaw_mo

        if not immediate and self._has_target:
            translation_jump = math.hypot(
                candidate_tx - self._target_tx,
                candidate_ty - self._target_ty,
            )
            yaw_jump = abs(_angle_diff(candidate_yaw, self._target_yaw))
            if (
                translation_jump > self._max_amcl_translation_jump
                or yaw_jump > self._max_amcl_yaw_jump
            ):
                self._log_rejection(
                    f"AMCL correction jump too large "
                    f"(translation={translation_jump:.2f}m, "
                    f"yaw={math.degrees(yaw_jump):.1f}deg)"
                )
                return

        self._target_tx = candidate_tx
        self._target_ty = candidate_ty
        self._target_yaw = candidate_yaw
        self._has_target = True
        if immediate:
            self._tx = self._target_tx
            self._ty = self._target_ty
            self._yaw = self._target_yaw
            self.get_logger().info(
                f"Applied /initialpose immediately: "
                f"t=({self._tx:.2f},{self._ty:.2f}) yaw={self._yaw:.2f}"
            )

    def _log_rejection(self, reason: str):
        self._reject_count += 1
        if self._reject_count == 1 or self._reject_count % 25 == 0:
            self.get_logger().warn(
                f"Ignoring pose update: {reason} "
                f"(rejected={self._reject_count})"
            )

    def _tick(self):
        alpha = 1.0 - math.exp(-self._period / max(self._tau, 1e-3))
        dx = (self._target_tx - self._tx) * alpha
        dy = (self._target_ty - self._ty) * alpha
        distance = math.hypot(dx, dy)
        max_distance = self._max_translation_rate * self._period
        if distance > max_distance > 0.0:
            scale = max_distance / distance
            dx *= scale
            dy *= scale
        self._tx += dx
        self._ty += dy
        yaw_step = _angle_diff(self._target_yaw, self._yaw) * alpha
        self._yaw += _clamp(yaw_step, self._max_yaw_rate * self._period)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "odom"
        t.transform.translation.x = self._tx
        t.transform.translation.y = self._ty
        t.transform.translation.z = self._tz
        t.transform.rotation = _yaw_to_quat(self._yaw)
        self._br.sendTransform(t)


def main():
    rclpy.init()
    node = MapTfBootstrap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
