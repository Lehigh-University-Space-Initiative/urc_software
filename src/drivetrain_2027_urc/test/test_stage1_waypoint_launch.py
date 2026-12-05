"""Exercise the installed waypoint-to-mock-arbiter pipeline with synthetic inputs."""

import json
import os
from pathlib import Path
import signal
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from cross_pkg_messages.msg import GPSData, RoverDriveCommand2027, WaypointCommand
from cross_pkg_messages.srv import SetDriveMode2027
from std_srvs.srv import Trigger
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
import rclpy
from rclpy.clock import Clock, ClockType
from sensor_msgs.msg import JointState
from std_msgs.msg import String


PREFIX = "/dcs_stage1"
FOLLOWER = ("WaypointFollower", PREFIX)
ARBITER = ("dcs_stage1_mock_arbiter", "/")
WHEEL_FIELDS = ("front_left_velocity", "rear_left_velocity",
                "front_right_velocity", "rear_right_velocity")
JOINTS = [field.replace("_velocity", "_wheel_joint") for field in WHEEL_FIELDS] + [
    "front_left_steering_joint", "front_right_steering_joint"]
STOPPED = (0.0,) * 4


@pytest.mark.launch_test
def generate_test_description():
    launch_file = Path(get_package_share_directory("drivetrain_2027_urc")) / "launch"
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file / "stage1_waypoint_mock.launch.py")),
            launch_arguments={"target_lat": "38.001", "target_lon": "-110.0"}.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestStage1Waypoint(unittest.TestCase):
    def assert_frame_age_check(self, frame):
        lib = Path(get_package_prefix("drivetrain_2027_urc")) / "lib" / "drivetrain_2027_urc"
        with patch.object(sys, "path", [str(lib), *sys.path]):
            from dcs_core import Arbiter, Mode
            from dcs_stage1 import Stage1, stamp_ns

        generated_at = stamp_ns(frame.header)
        self.assertGreater(generated_at, 0)
        for age_ms in (499, 500):
            with self.subTest(source_age_ms=age_ms):
                clock = SimpleNamespace(mono=0.0, ns=generated_at - 1_000_000)
                policy = Arbiter(lambda: clock.mono, lambda: clock.ns, require_waypoint_gps=True)
                policy.autonomy((0, 0, 0), (0, 0, 0), clock.ns, frame.fix_interval)
                self.assertTrue(policy.feedback(STOPPED, (0.0, 0.0), clock.ns))
                self.assertTrue(policy.request_mode(Mode.AUTONOMY)[0])
                clock.mono = 0.1
                clock.ns = generated_at + age_ms * 1_000_000
                self.assertTrue(policy.feedback(STOPPED, (0.0, 0.0), clock.ns))
                self.assertEqual(policy.status()["mode"], "AUTONOMY")
                self.assertGreater(generated_at, policy.mode_epoch)
                self.assertEqual(policy.last_stamp["autonomy"], 0)

                # Deliver the original frame to the installed adapter without changing its header.
                Stage1.autonomy(SimpleNamespace(policy=policy, publish=lambda: None), frame)
                command, status = policy.snapshot()
                if age_ms == 499:
                    self.assertTrue(all(speed > 0 for speed in command.wheels))
                    self.assertEqual((status["mode"], status["fault"]), ("AUTONOMY", ""))
                else:
                    self.assertEqual(command.wheels, STOPPED)
                    self.assertEqual((status["mode"], status["fault"]),
                                     ("DISABLED", "INVALID_OR_STALE_AUTONOMY"))

    def test_waypoint_handoff_and_source_loss(self, proc_info):
        rclpy.init()
        probe = rclpy.create_node("stage1_waypoint_test")
        clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        commands, wheels, statuses = [], [], []
        gps = probe.create_publisher(GPSData, PREFIX + "/gps_data", 1)
        feedback = probe.create_publisher(JointState, PREFIX + "/mock_feedback", 1)
        mode = probe.create_client(SetDriveMode2027, PREFIX + "/set_mode")
        probe.create_subscription(
            WaypointCommand, PREFIX + "/waypoint_command",
            lambda msg: commands.append((clock.now().nanoseconds, msg)), 10)
        probe.create_subscription(
            RoverDriveCommand2027, PREFIX + "/mock_command",
            lambda msg: wheels.append(tuple(getattr(msg, field) for field in WHEEL_FIELDS)), 10)
        probe.create_subscription(
            String, PREFIX + "/status", lambda msg: statuses.append(json.loads(msg.data)), 10)
        reset = probe.create_client(Trigger, PREFIX + "/reset_fault")
        latitude = 38.0
        next_input = 0.0

        def tick(send_gps):
            nonlocal next_input
            now = time.monotonic()
            if now >= next_input:
                next_input = now + 0.05
                stamp = clock.now().to_msg()
                joints = JointState(name=JOINTS, position=[0.0] * 6, velocity=[0.0] * 6)
                joints.header.stamp = stamp
                feedback.publish(joints)
                if send_gps:
                    fix = GPSData(status=1, course=0.0, sats=8)
                    fix.header.stamp = stamp
                    fix.lla.x, fix.lla.y = latitude, -110.0
                    gps.publish(fix)
            rclpy.spin_once(probe, timeout_sec=0.02)

        def wait(predicate, description, *, send_gps=True, timeout=4.0):
            until = time.monotonic() + timeout
            while time.monotonic() < until:
                tick(send_gps)
                if predicate():
                    return
            self.fail(f"Timed out waiting for {description}. Last status: {statuses[-1:]}")

        def observe(duration, *, send_gps):
            until = time.monotonic() + duration
            while time.monotonic() < until:
                tick(send_gps)

        def select(target, *, send_gps=True, accepted=True):
            request = SetDriveMode2027.Request(mode=target)
            future = mode.call_async(request)
            wait(future.done, "mode response", send_gps=send_gps)
            response = future.result()
            self.assertEqual(response.accepted, accepted, response.reason)
            self.assertEqual(response.current_mode, target if accepted else SetDriveMode2027.Request.DISABLED)

        def command_moves(frame):
            return bool(frame.twist.linear.x or frame.twist.angular.z)

        def state_is(selected, fault=""):
            return statuses and (statuses[-1]["mode"], statuses[-1]["fault"]) == (selected, fault)

        def verify_stopped_window(selected, *, send_gps, duration, expect_motion_command, fault=""):
            command_index = len(commands)
            output_index = len(wheels)
            status_index = len(statuses)
            observe(duration, send_gps=send_gps)
            self.assertGreaterEqual(len(commands) - command_index, 2)
            self.assertTrue(all(command_moves(msg) == expect_motion_command
                                for _, msg in commands[command_index:]))
            self.assertGreater(len(wheels), output_index)
            self.assertTrue(all(value == STOPPED for value in wheels[output_index:]))
            self.assertGreater(len(statuses), status_index)
            self.assertTrue(all(s["mode"] == selected and s["fault"] == fault
                                for s in statuses[status_index:]),
                            [(s["mode"], s["fault"]) for s in statuses[status_index:]])

        try:
            wait(lambda: mode.service_is_ready() and gps.get_subscription_count() == 1
                 and feedback.get_subscription_count() == 1 and state_is("DISABLED")
                 and statuses[-1]["feedback_fresh"] and commands and commands[-1][1].fix_interval == 0
                 and wheels and wheels[-1] == STOPPED,
                 "startup without GPS", send_gps=False)
            select(SetDriveMode2027.Request.AUTONOMY, send_gps=False, accepted=False)
            wait(lambda: commands[-1][1].fix_interval and command_moves(commands[-1][1]),
                 "live waypoint request while disabled")
            self.assertNotIn(PREFIX + "/autonomy_cmd_vel", dict(
                probe.get_subscriber_names_and_types_by_node(*ARBITER)))
            self.assertEqual(
                set(probe.get_node_names_and_namespaces()),
                {FOLLOWER, ARBITER, ("stage1_waypoint_test", "/")},
            )
            infrastructure = {"/rosout", "/parameter_events"}
            self.assertEqual(
                {name: types for name, types in probe.get_publisher_names_and_types_by_node(*FOLLOWER)
                 if name not in infrastructure},
                {PREFIX + "/waypoint_command": ["cross_pkg_messages/msg/WaypointCommand"]},
            )
            self.assertEqual(
                {name for name, _ in probe.get_publisher_names_and_types_by_node(*ARBITER)}
                - infrastructure, {PREFIX + "/mock_command", PREFIX + "/status"},
            )
            verify_stopped_window("DISABLED", send_gps=True, duration=0.3,
                                  expect_motion_command=True)
            received_at, frame = commands[-1]
            self.assertEqual(frame.header.frame_id, "base_link")
            generated_at = frame.header.stamp.sec * 1_000_000_000 + frame.header.stamp.nanosec
            self.assertTrue(0 <= received_at - generated_at < 500_000_000)

            select(SetDriveMode2027.Request.AUTONOMY)
            wait(lambda: state_is("AUTONOMY") and all(speed > 0 for speed in wheels[-1]),
                 "mock motion after explicit enable")
            interval = commands[-1][1].fix_interval
            latitude = 38.001
            wait(lambda: not command_moves(commands[-1][1]) and wheels[-1] == STOPPED,
                 "arrival with healthy GPS")
            verify_stopped_window("AUTONOMY", send_gps=True, duration=0.65,
                                  expect_motion_command=False)
            self.assertEqual(commands[-1][1].fix_interval, interval)
            latitude = 38.0
            wait(lambda: all(v > 0 for v in wheels[-1]), "motion before dropout")
            wait(lambda: not command_moves(commands[-1][1]) and wheels[-1] == STOPPED
                 and state_is("DISABLED", "GPS_LOSS") and commands[-1][1].fix_interval == 0,
                 "GPS loss latched with follower still publishing",
                 send_gps=False, timeout=0.8)
            verify_stopped_window("DISABLED", send_gps=False, duration=0.65,
                                  expect_motion_command=False, fault="GPS_LOSS")

            wait(lambda: command_moves(commands[-1][1]), "GPS recovery without a service call")
            self.assertNotEqual(commands[-1][1].fix_interval, interval)
            verify_stopped_window("DISABLED", send_gps=True, duration=0.65,
                                  expect_motion_command=True, fault="GPS_LOSS")
            select(SetDriveMode2027.Request.AUTONOMY, accepted=False)
            future = reset.call_async(Trigger.Request())
            wait(future.done, "explicit reset")
            self.assertTrue(future.result().success)
            wait(lambda: state_is("DISABLED"), "reset acknowledged")
            verify_stopped_window("DISABLED", send_gps=True, duration=0.3,
                                  expect_motion_command=True)
            select(SetDriveMode2027.Request.AUTONOMY)
            wait(lambda: state_is("AUTONOMY") and all(speed > 0 for speed in wheels[-1]),
                 "mock motion after explicit re-enable")
            frame = commands[-1][1]
            self.assertTrue(command_moves(frame))

            proc_info.assertWaitForStartup(process="WaypointFollower_node", timeout=3)
            follower = proc_info["WaypointFollower_node"]
            self.assertEqual(Path(follower.cmd[0]).name, "WaypointFollower_node")
            os.kill(follower.pid, signal.SIGINT)
            wait(lambda: probe.count_publishers(PREFIX + "/waypoint_command") == 0
                 and state_is("DISABLED", "COMMAND_TIMEOUT") and wheels[-1] == STOPPED
                 and statuses[-1]["feedback_fresh"],
                 "follower shutdown and command timeout with healthy mock feedback",
                 send_gps=False)
            proc_info.assertWaitForShutdown(process="WaypointFollower_node", timeout=3)
            self.assertTrue(all(s["physical_outputs_enabled"] is False for s in statuses))
            self.assert_frame_age_check(frame)
        finally:
            probe.destroy_node()
            rclpy.try_shutdown()
