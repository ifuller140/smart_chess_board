#!/usr/bin/env python3
"""
Limit Switch Node — publishes switch state via pigpio.

Limit switches are wired ACTIVE HIGH:
  - Pressed = 5V flows to GPIO → reads HIGH
  - Released = GPIO pulled LOW via internal pull-down

Publishes:
  /limit_switch/x_min  (Bool) — True when X limit pressed
  /limit_switch/y_min  (Bool) — True when Y limit pressed
  /limit_switch/clock_hit (Bool) — True when clock button pressed

Polled at 50Hz. A switch is only reported as pressed after it reads HIGH on
confirm_samples polls in a row (3 = held for about 40ms), so short electrical
spikes from the motors do not trigger an emergency stop.

Requires:
- pigpio daemon running: sudo pigpiod
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

import pigpio


class LimitSwitchNode(Node):
    def __init__(self):
        super().__init__('limit_switch_node')

        # Parameters
        self.declare_parameter('limit_switch_pins.x_min', 10)
        self.declare_parameter('limit_switch_pins.y_min', 9)
        self.declare_parameter('limit_switch_pins.clock_hit', 15)
        self.declare_parameter('poll_rate_hz', 50.0)
        self.declare_parameter('confirm_samples', 3)

        self.pin_x = self.get_parameter('limit_switch_pins.x_min').value
        self.pin_y = self.get_parameter('limit_switch_pins.y_min').value
        self.pin_clock = self.get_parameter('limit_switch_pins.clock_hit').value
        poll_rate = self.get_parameter('poll_rate_hz').value
        self.confirm_samples = max(1, self.get_parameter('confirm_samples').value)

        # pigpio connection
        self.pi = pigpio.pi()
        if not self.pi.connected:
            self.get_logger().fatal(
                "Cannot connect to pigpiod. Start with: sudo pigpiod")
            raise RuntimeError("pigpiod not running")

        # GPIO setup — active HIGH with pull-down
        for pin in [self.pin_x, self.pin_y, self.pin_clock]:
            self.pi.set_mode(pin, pigpio.INPUT)
            self.pi.set_pull_up_down(pin, pigpio.PUD_DOWN)

        self.get_logger().info(
            f"Limit switches (active HIGH, PUD_DOWN): "
            f"X={self.pin_x}, Y={self.pin_y}, Clock={self.pin_clock}")

        # Publishers
        self.x_pub = self.create_publisher(Bool, '/limit_switch/x_min', 10)
        self.y_pub = self.create_publisher(Bool, '/limit_switch/y_min', 10)
        self.clock_pub = self.create_publisher(Bool, '/limit_switch/clock_hit', 10)

        # Consecutive HIGH reads per pin, and last published state for logging
        self._high_count = {self.pin_x: 0, self.pin_y: 0, self.pin_clock: 0}
        self._pressed = {self.pin_x: False, self.pin_y: False, self.pin_clock: False}

        self._poll_timer = self.create_timer(1.0 / poll_rate, self._poll)

    def _filtered_read(self, pin: int, name: str) -> bool:
        """True once the pin has read HIGH confirm_samples times in a row."""
        if self.pi.read(pin) == 1:
            self._high_count[pin] += 1
        else:
            if 0 < self._high_count[pin] < self.confirm_samples:
                self.get_logger().warn(
                    f'{name}: ignored a short spike ({self._high_count[pin]} samples)')
            self._high_count[pin] = 0

        pressed = self._high_count[pin] >= self.confirm_samples
        if pressed and not self._pressed[pin]:
            self.get_logger().info(f'{name}: PRESSED')
        self._pressed[pin] = pressed
        return pressed

    def _poll(self):
        """Publish filtered switch state at poll rate."""
        self.x_pub.publish(Bool(data=self._filtered_read(self.pin_x, 'X limit')))
        self.y_pub.publish(Bool(data=self._filtered_read(self.pin_y, 'Y limit')))
        self.clock_pub.publish(Bool(data=self._filtered_read(self.pin_clock, 'Clock')))

    def destroy_node(self):
        if self.pi.connected:
            self.pi.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LimitSwitchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
