#!/usr/bin/env python3
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy

from can_interfaces.msg import CtrlCmd

KEY_TO_GEAR = {'1': 1, '2': 6}


def _qos():
    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
    )


class CtrlCmdKeyPub(Node):
    def __init__(self):
        super().__init__('ctrl_cmd_key_pub')

        self.declare_parameter('publish_hz', 50.0)
        self.declare_parameter('gear_when_enabled', 1)
        self.declare_parameter('x_linear_w', 0.05)
        self.declare_parameter('x_linear_s', -0.05)
        self.declare_parameter('y_linear_a', 0.0)
        self.declare_parameter('z_angular_a', 25.0)
        self.declare_parameter('ws_hold_idle_sec', 0.12)

        hz = float(self.get_parameter('publish_hz').value)
        self._gear = int(self.get_parameter('gear_when_enabled').value)
        self._xw = float(self.get_parameter('x_linear_w').value)
        self._xs = float(self.get_parameter('x_linear_s').value)
        self._ya = float(self.get_parameter('y_linear_a').value)
        self._za = float(self.get_parameter('z_angular_a').value)
        self._idle = float(self.get_parameter('ws_hold_idle_sec').value)

        self._pub = self.create_publisher(CtrlCmd, 'ctrl_cmd', _qos())
        self._last_ws = 0.0
        self._x_cmd = 0.0
        self._last_a = 0.0
        self._last_d = 0.0

        period = 1.0 / hz if hz > 0 else 0.02
        self.create_timer(period, self._tick)

        self.get_logger().info(
            '按键: 1→驻车档  2→四轮四转档  |  wsad 前后左右  |  Ctrl+C 退出'
        )

    def publish_stop(self):
        m = CtrlCmd()
        m.ctrl_cmd_gear = 1
        m.ctrl_cmd_x_linear = 0.0
        m.ctrl_cmd_y_linear = 0.0
        m.ctrl_cmd_z_angular = 0.0
        self._pub.publish(m)

    def _update_linear_from_hold(self):
        if (time.monotonic() - self._last_ws) > self._idle:
            self._x_cmd = 0.0

    def _a_hold_active(self, now: float) -> bool:
        return (now - self._last_a) <= self._idle

    def _d_hold_active(self, now: float) -> bool:
        return (now - self._last_d) <= self._idle

    def _refresh_ad_with_ws(self, now: float) -> None:
        if self._gear != 6:
            return
        if self._a_hold_active(now):
            self._last_a = now
        if self._d_hold_active(now):
            self._last_d = now

    def _refresh_ws_with_ad(self, now: float) -> None:
        if self._x_cmd != 0.0:
            self._last_ws = now

    def _make_msg(self) -> CtrlCmd:
        self._update_linear_from_hold()
        now = time.monotonic()
        a_on = self._a_hold_active(now)
        d_on = self._d_hold_active(now)

        y = 0.0
        z = 0.0
        if self._gear == 6:
            if a_on and d_on:
                if self._last_a >= self._last_d:
                    y, z = self._ya, self._za
                else:
                    y, z = self._ya, -self._za
            elif a_on:
                y, z = self._ya, self._za
            elif d_on:
                y, z = self._ya, -self._za

        m = CtrlCmd()
        m.ctrl_cmd_gear = self._gear
        m.ctrl_cmd_x_linear = float(self._x_cmd)
        m.ctrl_cmd_y_linear = float(y)
        m.ctrl_cmd_z_angular = float(z)
        return m

    def _tick(self):
        self._pub.publish(self._make_msg())

    def handle_key(self, c: str) -> None:
        if c in KEY_TO_GEAR:
            self._gear = KEY_TO_GEAR[c]
            return
        if c in ('w', 's'):
            now = time.monotonic()
            self._last_ws = now
            self._x_cmd = self._xw if c == 'w' else self._xs
            self._refresh_ad_with_ws(now)
            return
        if c == 'a':
            now = time.monotonic()
            self._last_a = now
            self._refresh_ws_with_ad(now)
            return
        if c == 'd':
            now = time.monotonic()
            self._last_d = now
            self._refresh_ws_with_ad(now)


def main():
    if not sys.stdin.isatty():
        print(
            'Run in an interactive terminal, e.g.: '
            'ros2 run can_control ctrl_cmd_key_pub',
            file=sys.stderr,
        )
        return 1

    rclpy.init()
    node = CtrlCmdKeyPub()
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            r, _, _ = select.select([sys.stdin], [], [], 0)
            if r:
                ch = sys.stdin.read(1)
                if ch == '\x03':
                    break
                node.handle_key(ch)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        for fn in (node.publish_stop, node.destroy_node, rclpy.shutdown):
            try:
                if fn is rclpy.shutdown and not rclpy.ok():
                    continue
                fn()
            except Exception:
                pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
