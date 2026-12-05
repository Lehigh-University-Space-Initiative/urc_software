"""Replay a real follower's decisions into Stage 1, intentionally skipping its no-fix frame."""
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from cross_pkg_messages.msg import GPSData, WaypointCommand
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import pytest
import rclpy
from rosgraph_msgs.msg import Clock


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package="navigation_urc", executable="WaypointFollower_node", parameters=[{
            "publish_waypoint_command": True, "use_sim_time": True,
            "target_lat": 38.001, "target_lon": -110.0}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestClockRewind(unittest.TestCase):
    def test_missed_no_fix_and_repeated_acquisition_stamp(self):
        lib = Path(get_package_prefix("drivetrain_2027_urc")) / "lib/drivetrain_2027_urc"
        with patch.object(sys, "path", [str(lib), *sys.path]):
            from dcs_core import Arbiter, Mode
            from dcs_stage1 import stamp_ns

        rclpy.init()
        probe = rclpy.create_node("clock_rewind_test")
        self.addCleanup(rclpy.try_shutdown)
        self.addCleanup(probe.destroy_node)
        gps = probe.create_publisher(GPSData, "/gps_data", 1)
        clock = probe.create_publisher(Clock, "/clock", 1)
        frames = []
        probe.create_subscription(WaypointCommand, "/waypoint_command", frames.append, 10)
        fix = GPSData(status=1, sats=8)
        fix.header.stamp = Time(sec=10)
        fix.lla.x, fix.lla.y = 38.0, -110.0

        def decision(at, healthy, send_fix=False):
            first = len(frames)
            end = time.monotonic() + 5
            while time.monotonic() < end:
                ros_time = Time(sec=at // 10**9, nanosec=at % 10**9)
                clock.publish(Clock(clock=ros_time))
                if send_fix:
                    gps.publish(fix)
                rclpy.spin_once(probe, timeout_sec=0.02)
                for frame in frames[first:]:
                    if stamp_ns(frame.header) == at and bool(frame.fix_interval) == healthy:
                        return frame
            self.fail(f"No decision at {at} with GPS usable={healthy}")

        now = 10_000_000_000
        arbiter = Arbiter(lambda: 1.0, lambda: now, require_waypoint_gps=True)
        stopped = (0.0,) * 4

        def deliver(frame):
            return arbiter.autonomy((frame.twist.linear.x, 0, 0), (0, 0, frame.twist.angular.z),
                                    stamp_ns(frame.header), frame.fix_interval)

        first = decision(now, True, send_fix=True)
        deliver(first)
        self.assertTrue(arbiter.feedback(stopped, (0, 0), now))
        self.assertTrue(arbiter.request_mode(Mode.AUTONOMY)[0])
        now += 10_000_000
        self.assertTrue(deliver(decision(now, True)))
        self.assertTrue(all(v > 0 for v in arbiter.poll().wheels))

        # Only the follower sees this rewind and the no-fix decision.
        missing = decision(9_000_000_000, False)
        self.assertEqual(missing.twist.linear.x, 0.0)
        now += 10_000_000
        recovered = decision(now, True, send_fix=True)  # Same GPSData, including its 10 s stamp.
        self.assertGreater(recovered.twist.linear.x, 0)
        self.assertNotEqual(recovered.fix_interval, first.fix_interval)
        self.assertFalse(deliver(recovered))
        self.assertEqual((arbiter.mode, arbiter.fault, arbiter.poll().wheels),
                         (Mode.DISABLED, "GPS_LOSS", stopped))
        now += 10_000_000
        self.assertTrue(arbiter.feedback(stopped, (0, 0), now))
        self.assertFalse(deliver(decision(now, True)))
        self.assertFalse(arbiter.request_mode(Mode.AUTONOMY)[0])
        self.assertTrue(arbiter.reset_fault()[0])
        now += 10_000_000
        self.assertFalse(deliver(decision(now, True)))
        self.assertEqual((arbiter.mode, arbiter.poll().wheels), (Mode.DISABLED, stopped))
        self.assertTrue(arbiter.request_mode(Mode.AUTONOMY)[0])
        self.assertEqual(arbiter.poll().wheels, stopped)
        now += 10_000_000
        self.assertTrue(deliver(decision(now, True)))
        self.assertTrue(all(v > 0 for v in arbiter.poll().wheels))
