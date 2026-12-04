"""Hardware-free JoyMapper regression using two synthetic Joy streams and /cmd_vel."""

import time
import unittest

from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy


NEUTRAL = (0.0, 0.0)
HELD = (0.75, 0.25)
DRIVE_REQUEST = (-0.5, 30.0)
STOP = (0.0, 0.0)
INPUT_TIMEOUT = 0.250
MAX_STOP_DELAY = 0.330  # 250 ms lease, 25 ms watchdog tick, 55 ms scheduling margin.


@pytest.mark.launch_test
def generate_test_description():
    """Run only the installed mapper, with no device drivers or velocity consumers."""
    return LaunchDescription(
        [
            Node(package="base_station_urc", executable="JoyMapper_node"),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestJoyMapper(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node("joy_mapper_test")
        self.addCleanup(rclpy.shutdown)
        self.addCleanup(self.node.destroy_node)
        self.inputs = [self.node.create_publisher(Joy, f"/joy{index}", 10) for index in range(2)]
        self.commands = []
        self.last_sent = [None, None]
        self.node.create_subscription(Twist, "/cmd_vel", self.record_command, 10)
        self.assertTrue(
            self.wait_for(
                lambda: all(publisher.get_subscription_count() > 0 for publisher in self.inputs)
                and self.node.count_publishers("/cmd_vel") > 0,
                timeout=10.0,
            ),
            "JoyMapper did not match the input and output topics",
        )

    def record_command(self, msg):
        self.commands.append((time.monotonic(), (msg.linear.x, msg.angular.y)))

    def joy_message(self, axes):
        generated = time.monotonic()
        msg = Joy()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.axes = axes
        return generated, msg

    def publish(self, index, sample):
        generated, msg = sample
        self.inputs[index].publish(msg)
        self.last_sent[index] = generated

    def wait_for(self, condition, timeout, axes=(None, None)):
        """Service callbacks and publish requested streams at the driver's 20 Hz default."""
        end = time.monotonic() + timeout
        next_sample = time.monotonic()
        while time.monotonic() < end:
            if condition():
                return True
            now = time.monotonic()
            if now >= next_sample:
                for index, axis in enumerate(axes):
                    if axis is not None:
                        self.publish(index, self.joy_message([0.0, axis]))
                next_sample = now + 0.050
            rclpy.spin_once(self.node, timeout_sec=0.005)
        return condition()

    def stream(self, seconds, axes):
        self.wait_for(lambda: False, timeout=seconds, axes=axes)

    def assert_no_motion(self, seconds, axes):
        since = len(self.commands)
        self.stream(seconds, axes)
        self.assertTrue(all(request == STOP for _, request in self.commands[since:]))

    def center_and_drive(self):
        self.assert_no_motion(0.150, NEUTRAL)
        self.wait_for_drive(DRIVE_REQUEST)
        self.stream(0.075, HELD)

    def wait_for_drive(self, request):
        since = len(self.commands)
        self.assertTrue(
            self.wait_for(
                lambda: any(command == request for _, command in self.commands[since:]),
                timeout=1.0,
                axes=HELD,
            ),
            f"Missing drive request {request}",
        )

    def wait_for_stop(self, since, axes, timeout=MAX_STOP_DELAY):
        self.assertTrue(
            self.wait_for(
                lambda: any(command == STOP for _, command in self.commands[since:]),
                timeout=timeout,
                axes=axes,
            ),
            "JoyMapper did not publish a zero request",
        )
        return next(when for when, command in self.commands[since:] if command == STOP)

    def assert_dropout_stop(self, label, last_generated, axes):
        zero_at = self.wait_for_stop(len(self.commands), axes)
        delay = zero_at - last_generated
        print(f"{label}: zero request after {delay * 1000:.1f} ms", flush=True)
        self.assertGreaterEqual(delay, INPUT_TIMEOUT - 0.010)
        self.assertLessEqual(delay, MAX_STOP_DELAY)
        since = len(self.commands)
        self.stream(0.100, axes)
        self.assertEqual(self.commands[since:], [], "Expected a single zero on dropout")

    def check_out_of_order_drive(self):
        old = self.joy_message([0.0, 0.0])
        self.stream(0.060, HELD)
        newer = self.joy_message([0.0, 0.5])
        self.publish(0, newer)
        expected = (-0.375, 15.0)
        since = len(self.commands)
        peer_only = (None, HELD[1])
        self.stream(0.120, peer_only)
        self.assertIn(expected, [command for _, command in self.commands[since:]])

        self.assertLess(time.monotonic() - old[0], INPUT_TIMEOUT)
        since = len(self.commands)
        # Leave joy0 silent after the delayed sample so it cannot be overwritten by a new one.
        self.publish(0, old)
        self.stream(0.025, peer_only)
        self.assertLess(time.monotonic() - old[0], INPUT_TIMEOUT)
        zero_at = self.wait_for_stop(since, peer_only)
        delay = zero_at - newer[0]
        print(f"Out-of-order input: zero request after {delay * 1000:.1f} ms", flush=True)
        self.assertGreaterEqual(delay, INPUT_TIMEOUT - 0.010)
        self.assertLessEqual(delay, MAX_STOP_DELAY)
        before_stop = [command for when, command in self.commands[since:] if when < zero_at]
        self.assertTrue(before_stop, "Expected live peer requests after the older sample arrived")
        self.assertTrue(all(command == expected for command in before_stop))

    def check_out_of_order_neutral(self):
        old_neutral = self.joy_message([0.0, 0.0])
        self.assert_no_motion(0.105, (HELD[0], 0.0))
        self.assertLess(time.monotonic() - old_neutral[0], INPUT_TIMEOUT)
        self.publish(0, old_neutral)
        self.assert_no_motion(0.040, (None, 0.0))
        self.assertLess(time.monotonic() - old_neutral[0], INPUT_TIMEOUT)
        self.assert_no_motion(0.150, (None, HELD[1]))

    def check_malformed_axes(self, index, axes):
        self.center_and_drive()
        old_neutral = self.joy_message([0.0, 0.0])
        self.publish(index, self.joy_message(axes))
        peer_neutral = (None, 0.0) if index == 0 else (0.0, None)
        zero_at = self.wait_for_stop(len(self.commands), peer_neutral, timeout=0.150)
        self.assertLess(zero_at - self.last_sent[index], 0.150)
        since = len(self.commands)
        self.stream(0.055, peer_neutral)
        self.assertEqual(self.commands[since:], [], "Expected a single zero on invalid input")
        self.assertLess(time.monotonic() - old_neutral[0], INPUT_TIMEOUT)
        self.publish(index, old_neutral)
        self.assert_no_motion(0.040, peer_neutral)
        peer_held = (None, HELD[1]) if index == 0 else (HELD[0], None)
        self.assert_no_motion(0.120, peer_held)

    def test_independent_stop_and_neutral_recovery(self):
        # Humble rclpy can check the output publisher in the graph but does not expose
        # the subscriber match count. Keep the held stream live across discovery.
        self.assert_no_motion(0.500, HELD)
        for missing, remaining in [(0, (None, HELD[1])), (1, (HELD[0], None))]:
            with self.subTest(missing=missing):
                self.center_and_drive()
                self.assert_dropout_stop(f"joy{missing} dropout", self.last_sent[missing], remaining)
                self.assert_no_motion(0.125, HELD)
                self.assert_no_motion(0.125, (0.0, HELD[1]))
                # Deflect joy0 before centering joy1 to avoid a brief, valid neutral pair.
                self.assert_no_motion(0.075, HELD)
                self.assert_no_motion(0.125, (HELD[0], 0.0))

        self.center_and_drive()
        self.assert_dropout_stop("Both silent", min(self.last_sent), (None, None))

        for index in range(2):
            for axes in ([], [0.0]):
                with self.subTest(joystick=index, axes=axes):
                    self.check_malformed_axes(index, axes)
        self.check_malformed_axes(0, [0.0, float("nan")])
        self.check_malformed_axes(1, [0.0, 1.1])

        self.center_and_drive()
        self.check_out_of_order_drive()
        self.check_out_of_order_neutral()
        self.center_and_drive()
        self.check_swap_parameter()

    def check_swap_parameter(self):
        """Toggle the mapping in the same test that owns the running mapper."""
        client = self.node.create_client(SetParameters, "/joy_mapper/set_parameters")
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        request = SetParameters.Request()
        request.parameters = [Parameter("swap_joysticks", value=False).to_parameter_msg()]
        future = client.call_async(request)
        self.assertTrue(self.wait_for(future.done, timeout=5.0, axes=HELD))
        self.assertTrue(future.result().results[0].successful)
        self.wait_for_drive((-0.5, -30.0))
