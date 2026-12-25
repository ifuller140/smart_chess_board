#!/usr/bin/env python3
"""
Servo Test Suite.

Tests:
1. Z-axis servo (gantry magnet lift)
2. Clock servo (hits clock button after computer move)

Calls the services of servo_node and clock_servo_node, so positions come from
pins.yaml and no direct GPIO access or sudo is needed. The full launch (or
both nodes and pigpiod) must be running.
"""

import time
from typing import List

from ..base_test import HardwareTest, TestStep


class ServoTest(HardwareTest):
    """
    Test both servos: Z-axis (gantry) and clock button.
    """

    @property
    def name(self) -> str:
        return "Servo"

    @property
    def description(self) -> str:
        return "Test Z-axis and clock button servos via ROS services"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._node = None
        self._executor = None
        self._engaged = False

    def setup(self) -> bool:
        """Create a node with its own executor for the service calls."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor

        self._node = rclpy.create_node("servo_test_node")
        # Own executor: the test runner is already spinning the global one.
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        return True

    def teardown(self):
        """Release the magnet if a failure left it engaged, then clean up."""
        if self._engaged:
            self._call("/servo/release")
        if self._executor is not None:
            self._executor.shutdown()
            self._executor = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None

    def _call(self, service: str, timeout: float = 5.0) -> bool:
        """Call a std_srvs/Trigger service and return whether it succeeded."""
        from std_srvs.srv import Trigger

        client = self._node.create_client(Trigger, service)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                print(f"  [ERROR] {service} is not available. Is the launch running?")
                return False
            future = client.call_async(Trigger.Request())
            deadline = time.time() + timeout
            while not future.done() and time.time() < deadline:
                self._executor.spin_once(timeout_sec=0.1)
            if not future.done():
                print(f"  [ERROR] {service} did not answer in {timeout:.0f} s")
                return False
            result = future.result()
            if not result.success:
                print(f"  [ERROR] {service}: {result.message}")
            return result.success
        finally:
            self._node.destroy_client(client)

    def get_steps(self) -> List[TestStep]:
        """Define test steps."""
        return [
            # Z-axis servo test
            TestStep(
                name="Z-Axis Servo Test",
                display_text="Z SERVO",
                action=self._test_z_servo,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=30.0,
                success_message="Z OK?",
                failure_message="Z FAIL"
            ),

            # Confirm Z-axis
            TestStep(
                name="Confirm Z-Axis",
                display_text="Z OK?",
                action=lambda: True,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=30.0,
                success_message="Z CONF",
                failure_message="Z BAD"
            ),

            # Clock servo test
            TestStep(
                name="Clock Servo Test",
                display_text="CLK SRV",
                action=self._test_clock_servo,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=30.0,
                success_message="CLK OK?",
                failure_message="CLK FAIL"
            ),

            # Confirm clock servo
            TestStep(
                name="Confirm Clock Servo",
                display_text="CLK OK?",
                action=lambda: True,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=30.0,
                success_message="CLK CONF",
                failure_message="CLK BAD"
            ),
        ]

    def _test_z_servo(self) -> bool:
        """Engage the magnet, then release it."""
        print("  Engaging magnet...")
        self._engaged = True
        if not self._call("/servo/engage"):
            return False
        time.sleep(1.0)

        print("  Releasing magnet...")
        if not self._call("/servo/release"):
            return False
        self._engaged = False
        return True

    def _test_clock_servo(self) -> bool:
        """Press the clock button once."""
        print("  Pressing the clock button...")
        return self._call("/clock/hit")
