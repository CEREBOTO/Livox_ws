#!/usr/bin/env python3
"""
cmd_vel 桥接：Nav2 Twist (m/s, rad/s) → 底盘 CtrlCmd

键盘遥控在「行驶」时固定 gear=6（四轮四转），停车只把速度置 0；
若在速度为 0 时切回 gear=1（驻车），底盘常会卡住或只切档不动。
因此本节点在导航过程中保持 drive_gear，超时后只清零速度、仍保持行驶档。
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from can_interfaces.msg import CtrlCmd


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__("cmd_vel_bridge")

        self.declare_parameter("max_linear_x", 0.2)
        self.declare_parameter("max_angular_z", 0.6)       # rad/s（Nav2）
        self.declare_parameter("max_angular_deg", 25.0)    # deg/s（底盘）
        self.declare_parameter("angular_deadband", 0.03)   # rad/s
        self.declare_parameter("max_angular_accel", 0.5)   # rad/s²
        self.declare_parameter("angular_to_deg", True)
        self.declare_parameter("drive_gear", 6)
        self.declare_parameter("idle_gear", 6)             # 默认也保持行驶档，避免反复进驻车
        self.declare_parameter("use_parking_gear_on_idle", False)
        self.declare_parameter("publish_hz", 50.0)
        self.declare_parameter("cmd_timeout", 1.0)

        self._max_lx = float(self.get_parameter("max_linear_x").value)
        self._max_az = float(self.get_parameter("max_angular_z").value)
        self._max_adeg = float(self.get_parameter("max_angular_deg").value)
        self._angular_deadband = float(
            self.get_parameter("angular_deadband").value
        )
        self._max_angular_accel = float(
            self.get_parameter("max_angular_accel").value
        )
        self._to_deg = bool(self.get_parameter("angular_to_deg").value)
        self._drive_gear = int(self.get_parameter("drive_gear").value)
        self._idle_gear = int(self.get_parameter("idle_gear").value)
        self._park_on_idle = bool(self.get_parameter("use_parking_gear_on_idle").value)
        hz = float(self.get_parameter("publish_hz").value)
        timeout = float(self.get_parameter("cmd_timeout").value)

        self._sub = self.create_subscription(Twist, "/cmd_vel", self._cb, 10)
        self._pub = self.create_publisher(CtrlCmd, "ctrl_cmd", 10)

        self._last_time = self.get_clock().now()
        self._timeout = rclpy.duration.Duration(seconds=timeout)

        period = 1.0 / hz if hz > 0 else 0.02
        self._period = period
        self.create_timer(period, self._tick)

        self._lx = 0.0
        self._target_lx = 0.0
        self._az_rad = 0.0
        self._target_az_rad = 0.0
        self._log_count = 0

        self.get_logger().info(
            f"cmd_vel_bridge: rad→deg={self._to_deg}, "
            f"max_lin={self._max_lx} m/s, max_ang={self._max_az} rad/s "
            f"→ ≤{self._max_adeg} deg/s, gear={self._drive_gear} "
            f"(park_on_idle={self._park_on_idle})"
        )

    def _cb(self, msg: Twist):
        raw_lx = float(msg.linear.x)
        raw_az = float(msg.angular.z)

        # 对整组 Twist 同比缩放，而不是分别裁剪 v、w。分别裁剪会改变
        # k=w/v，使底盘在弯道中切出比控制器要求更大的转弯半径。
        effective_max_az = self._max_az
        if self._to_deg:
            effective_max_az = min(
                effective_max_az,
                math.radians(self._max_adeg),
            )
        scale = 1.0
        if abs(raw_lx) > self._max_lx > 0.0:
            scale = min(scale, self._max_lx / abs(raw_lx))
        if abs(raw_az) > effective_max_az > 0.0:
            scale = min(scale, effective_max_az / abs(raw_az))

        self._target_lx = raw_lx * scale
        target_az = raw_az * scale
        self._target_az_rad = (
            0.0 if abs(target_az) < self._angular_deadband else target_az
        )
        self._last_time = self.get_clock().now()

    def _tick(self):
        now = self.get_clock().now()
        timed_out = (now - self._last_time) > self._timeout
        if timed_out:
            self._lx = 0.0
            self._target_lx = 0.0
            self._az_rad = 0.0
            self._target_az_rad = 0.0
        else:
            max_step = self._max_angular_accel * self._period
            delta = self._target_az_rad - self._az_rad
            self._az_rad += min(max(delta, -max_step), max_step)

            # 角速度受加速度限制尚未跟上时，线速度也同比降低，避免转弯
            # 入口处先直冲一段再开始转向。方向反转期间先停线速度。
            ramp_scale = 1.0
            if abs(self._target_az_rad) >= self._angular_deadband:
                if self._az_rad * self._target_az_rad <= 0.0:
                    ramp_scale = 0.0
                elif abs(self._az_rad) < abs(self._target_az_rad):
                    ramp_scale = abs(self._az_rad / self._target_az_rad)
            self._lx = self._target_lx * ramp_scale

        if self._to_deg:
            az = self._az_rad * (180.0 / math.pi)
        else:
            az = self._az_rad
        az = min(max(az, -self._max_adeg), self._max_adeg)

        moving = abs(self._lx) > 1e-4 or abs(az) > 1e-3
        if self._park_on_idle and timed_out and not moving:
            gear = self._idle_gear
        else:
            gear = self._drive_gear

        msg = CtrlCmd()
        msg.ctrl_cmd_gear = gear
        msg.ctrl_cmd_x_linear = float(self._lx)
        msg.ctrl_cmd_y_linear = 0.0
        msg.ctrl_cmd_z_angular = float(az)
        self._pub.publish(msg)

        self._log_count += 1
        if moving and self._log_count % 50 == 1:
            self.get_logger().info(
                f"ctrl_cmd: gear={gear} lin={self._lx:.3f} ang_deg={az:.1f}",
                throttle_duration_sec=1.0,
            )


def main():
    rclpy.init()
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
