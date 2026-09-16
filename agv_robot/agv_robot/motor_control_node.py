"""motor_control_node — ROS 2 node: /cmd_pwm → I2C → Motor HAT.

Subscribes to /cmd_pwm (std_msgs/String, JSON format):
    {"left": <-100..100>, "right": <-100..100>}

Safety: auto-stops motors if no command received within timeout.
"""

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from agv_robot.lib.motor_hat import MotorHAT


class MotorControlNode(Node):

    def __init__(self):
        super().__init__('motor_control')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_addr', 0x40)
        self.declare_parameter('pwm_freq', 1000)
        self.declare_parameter('timeout_ms', 500)
        self.declare_parameter('invert_left', False)
        self.declare_parameter('invert_right', False)
        self.declare_parameter('swap_motors', False)

        bus  = self.get_parameter('i2c_bus').value
        addr = self.get_parameter('i2c_addr').value
        freq = self.get_parameter('pwm_freq').value
        self._timeout = self.get_parameter('timeout_ms').value / 1000.0
        inv_l = self.get_parameter('invert_left').value
        inv_r = self.get_parameter('invert_right').value
        self._swap = self.get_parameter('swap_motors').value

        # ── Hardware ──────────────────────────────────────────
        self._hat = MotorHAT(bus, addr, freq, invert_left=inv_l, invert_right=inv_r)
        self._last_cmd_time = time.time()
        self._is_stopped = False

        # ── ROS Interfaces ────────────────────────────────────
        self.create_subscription(String, '/cmd_pwm', self._on_cmd, 10)
        self.create_timer(0.1, self._check_timeout)  # 10 Hz safety check

        self.get_logger().info(
            f'Motor control ready (bus={bus}, addr=0x{addr:02X}, '
            f'freq={freq}Hz, timeout={self._timeout}s)'
        )

    def _on_cmd(self, msg: String):
        """Handle motor command from /cmd_pwm topic."""
        try:
            data = json.loads(msg.data)
            left  = int(data.get('left', 0))
            right = int(data.get('right', 0))
            if self._swap:
                left, right = right, left
            self._hat.set_motors(left, right)
            self._last_cmd_time = time.time()
            self._is_stopped = False
        except (json.JSONDecodeError, KeyError, ValueError, TypeError) as e:
            self.get_logger().warn(f'Invalid /cmd_pwm payload: {e}')

    def _check_timeout(self):
        """Safety: stop motors if no command received recently (once only)."""
        if time.time() - self._last_cmd_time > self._timeout:
            if not self._is_stopped:
                self._hat.stop()
                self._is_stopped = True

    def destroy_node(self):
        self.get_logger().info('Shutting down motor control...')
        self._hat.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
