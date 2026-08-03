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
        # 纯旋转锁：当目标线速度≈0 且目标角速度超过此阈值(rad/s)时，
        # 锁定线速度为 0，等角速度 ramp 到目标的该比例后才解除，防止自旋未完就向前冲
        self.declare_parameter("rotate_first_angular_threshold", 0.05)
        self.declare_parameter("rotate_first_unlock_ratio", 0.95)
        # 旋转锁解除后，线速度从 0 线性爬坡到正常值的时长(秒)
        self.declare_parameter("post_rotate_delay", 1.5)
        # 旋转锁解除后，线速度从 0 线性爬坡到正常值的时长(秒)；0=跳过直接放行
        self.declare_parameter("post_rotate_v_ramp", 1.0)
        # STOP_ROTATE 阶段：ω 降到该阈值(rad/s)以下视为已停转，进入 POST_DELAY
        self.declare_parameter("stop_rotate_threshold", 0.01)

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

        self._rotate_first_threshold = float(
            self.get_parameter("rotate_first_angular_threshold").value
        )
        self._rotate_unlock_ratio = float(
            self.get_parameter("rotate_first_unlock_ratio").value
        )
        self._post_rotate_delay = float(
            self.get_parameter("post_rotate_delay").value
        )
        self._post_rotate_v_ramp = float(
            self.get_parameter("post_rotate_v_ramp").value
        )
        self._stop_rotate_threshold = float(
            self.get_parameter("stop_rotate_threshold").value
        )

        self._lx = 0.0
        self._target_lx = 0.0
        self._az_rad = 0.0
        self._target_az_rad = 0.0
        # ─── 统一状态机：NORMAL/ROTATING/STOP_ROTATE/POST_DELAY/POST_RAMP ───
        # 状态值: 0=NORMAL, 1=ROTATING, 2=STOP_ROTATE, 3=POST_DELAY, 4=POST_RAMP
        self._state = 0                      # 当前状态
        self._state_start = None             # 进入当前状态的时刻
        self._state_v_target = 0.0           # ROTATING→STOP_ROTATE 时的 v 快照（用于后续爬坡）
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
            self._state = 0
            self._state_start = None
        else:
            # ─── ω ramp（始终运行，不修改 _target_az_rad，只平滑输出）───
            max_step = self._max_angular_accel * self._period
            delta = self._target_az_rad - self._az_rad
            self._az_rad += min(max(delta, -max_step), max_step)

            # ─── 纯旋转判定 ───
            is_pure_rotate = (
                abs(self._target_lx) < 1e-4
                and abs(self._target_az_rad) >= self._rotate_first_threshold
            )

            # ─── 统一状态机 ───
            # 0=NORMAL, 1=ROTATING, 2=STOP_ROTATE, 3=POST_DELAY, 4=POST_RAMP
            if self._state == 0:  # NORMAL
                if is_pure_rotate:
                    self._state = 1
                    self._state_start = now
                    self.get_logger().info("state NORMAL→ROTATING: pure rotate detected")
                # NORMAL 下的 v 计算（非旋转锁期，v 自然输出）
                ramp_scale = 1.0
                if abs(self._target_az_rad) >= self._angular_deadband:
                    if self._az_rad * self._target_az_rad <= 0.0:
                        ramp_scale = 0.0
                    elif abs(self._az_rad) < abs(self._target_az_rad):
                        ramp_scale = abs(self._az_rad / self._target_az_rad)
                self._lx = self._target_lx * ramp_scale

            elif self._state == 1:  # ROTATING
                # v=0 锁定，ω 自由 ramp
                self._lx = 0.0
                # 退出条件：不再是纯旋转指令，或 ω 已达标 → 进入 STOP_ROTATE
                if not is_pure_rotate:
                    self._state = 0
                    self._state_start = None
                    self.get_logger().info("state ROTATING→NORMAL: rotate cmd ended")
                elif abs(self._az_rad) >= abs(self._target_az_rad) * self._rotate_unlock_ratio:
                    elapsed_rot = (now - self._state_start).nanoseconds * 1e-9
                    self.get_logger().info(
                        f"state ROTATING→STOP_ROTATE: az_rad={self._az_rad:.3f} "
                        f"target={self._target_az_rad:.3f} rotate_duration={elapsed_rot:.2f}s"
                    )
                    self._state = 2  # STOP_ROTATE
                    self._state_start = now
                    # 快照当前 v 目标（此时 _target_lx 为 0，用于后续爬坡）
                    self._state_v_target = float(self._target_lx)
                    # 覆写 ω 目标为 0，利用已有 ramp 机制减速
                    self._target_az_rad = 0.0

            elif self._state == 2:  # STOP_ROTATE: ω ramp 减速到静止
                # v=0 锁定，ω 已覆写 _target_az_rad=0，ramp 机制在 tick 顶部自动减速
                self._lx = 0.0
                # 退出条件：ω 已降到几乎为 0
                if abs(self._az_rad) < self._stop_rotate_threshold:
                    elapsed_stop = (now - self._state_start).nanoseconds * 1e-9
                    self.get_logger().info(
                        f"state STOP_ROTATE→POST_DELAY: az_rad={self._az_rad:.4f} "
                        f"stop_duration={elapsed_stop:.2f}s, delay={self._post_rotate_delay}s"
                    )
                    self._state = 3  # POST_DELAY
                    self._state_start = now

            elif self._state == 3:  # POST_DELAY: v=0, ω=0, 等待四轮机械回正
                self._lx = 0.0
                # 覆写 ω 目标为 0，确保不因 Nav2 后续指令导致 ω 回升
                self._target_az_rad = 0.0
                elapsed = (now - self._state_start).nanoseconds * 1e-9
                if self._post_rotate_delay <= 0 or elapsed >= self._post_rotate_delay:
                    self._state = 4  # POST_RAMP
                    self._state_start = now
                    self.get_logger().info("state POST_DELAY→POST_RAMP: v ramp start")

            elif self._state == 4:  # POST_RAMP: v 线性爬坡, ω 恢复跟随 Nav2
                elapsed = (now - self._state_start).nanoseconds * 1e-9
                if self._post_rotate_v_ramp > 0:
                    ratio = min(elapsed / self._post_rotate_v_ramp, 1.0)
                else:
                    ratio = 1.0
                # 爬坡目标跟随 Nav2 最新规划值
                target_lx = (
                    float(self._target_lx)
                    if abs(float(self._target_lx)) > 1e-4
                    else self._state_v_target
                )
                self._lx = target_lx * ratio

                if elapsed >= self._post_rotate_v_ramp or self._post_rotate_v_ramp <= 0:
                    self._state = 0  # NORMAL
                    self._state_start = None
                    self.get_logger().info(
                        "state POST_RAMP→NORMAL: v ramp done, full control resumed"
                    )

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
