"""Real ROS interfaces with explicitly synthetic joint feedback; never physical motor control."""
import json
import math
import time
import unittest
import os
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch
from ament_index_python.packages import get_package_prefix, get_package_share_directory

import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from cross_pkg_messages.msg import RoverDriveCommand2027
from cross_pkg_messages.srv import SetDriveMode2027
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

PREFIX = "/dcs_stage1"
FIELDS = ("front_left_velocity", "rear_left_velocity", "front_right_velocity", "rear_right_velocity")
JOINTS = [s.replace("_velocity", "_wheel_joint") for s in FIELDS] + [
    "front_left_steering_joint", "front_right_steering_joint"]


@pytest.mark.launch_test
def generate_test_description():
    stage1_launch = os.path.join(
        get_package_share_directory("drivetrain_2027_urc"), "launch", "stage1_mock.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(stage1_launch)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestStage1(unittest.TestCase):
    def test_publish_deadline_snapshot(self):
        installed_lib = os.path.join(
            get_package_prefix("drivetrain_2027_urc"), "lib", "drivetrain_2027_urc")
        with patch.object(sys, "path", [installed_lib, *sys.path]):
            from dcs_core import Arbiter, Command, Mode
            from dcs_stage1 import Stage1, stamp_ns

        for deadline_name, fault in (("command_deadline", "COMMAND_TIMEOUT"),
                                     ("feedback_deadline", "FEEDBACK_TIMEOUT")):
            with self.subTest(deadline=deadline_name):
                clock = SimpleNamespace(mono=0.0, ns=1_000_000_000)

                def set_time(seconds):
                    clock.mono = seconds
                    clock.ns = 1_000_000_000 + round(seconds * 1e9)

                monotonic = Mock(side_effect=lambda: clock.mono)
                policy = Arbiter(monotonic, lambda: clock.ns)
                stopped = (0.0,) * 4
                moving = (1.0,) * 4
                measured_steering = (0.1, -0.1)
                requested_steering = (0.2, -0.2)
                self.assertTrue(policy.feedback(stopped, measured_steering, clock.ns))
                self.assertTrue(policy.request_mode(Mode.MANUAL)[0])
                set_time(0.1)
                self.assertTrue(policy.manual(Command(moving, requested_steering), clock.ns))
                if deadline_name == "command_deadline":
                    set_time(0.3)
                    self.assertTrue(policy.feedback(stopped, measured_steering, clock.ns))

                deadline = getattr(policy, deadline_name)
                set_time(deadline - 0.001)
                commands, statuses = [], []

                def capture_command(msg):
                    wheels = tuple(getattr(msg, name) for name in FIELDS)
                    steering = (msg.front_left_steering, msg.front_right_steering)
                    commands.append((wheels, steering, stamp_ns(msg.header)))
                    # Cross the deadline between sending the command and sending its status.
                    set_time(deadline)

                adapter = SimpleNamespace(
                    policy=policy,
                    system_clock=SimpleNamespace(now=lambda: Time(nanoseconds=clock.ns)),
                    output=SimpleNamespace(publish=capture_command),
                    state=SimpleNamespace(publish=lambda msg: statuses.append(json.loads(msg.data))),
                )
                monotonic.reset_mock()
                first_stamp = clock.ns
                Stage1.publish(adapter)
                self.assertEqual(commands, [(moving, requested_steering, first_stamp)])
                self.assertEqual(statuses[0]["mode"], "MANUAL")
                self.assertEqual(statuses[0]["fault"], "")
                self.assertTrue(statuses[0]["feedback_fresh"])
                self.assertFalse(statuses[0]["physical_outputs_enabled"])
                self.assertEqual(monotonic.call_count, 1)

                second_stamp = clock.ns
                Stage1.publish(adapter)
                self.assertEqual(commands[1:], [(stopped, measured_steering, second_stamp)])
                self.assertEqual(statuses[1]["mode"], "DISABLED")
                self.assertEqual(statuses[1]["fault"], fault)
                self.assertEqual(statuses[1]["feedback_fresh"], fault == "COMMAND_TIMEOUT")
                self.assertFalse(statuses[1]["physical_outputs_enabled"])
                self.assertEqual(policy.fault, fault)
                self.assertEqual(monotonic.call_count, 2)

    def test_interfaces_and_safety(self):
        rclpy.init()
        probe = rclpy.create_node("stage1_mock_test")
        clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        status = {}
        physical_permissions = []
        outputs = []
        manual = probe.create_publisher(RoverDriveCommand2027, PREFIX + "/manual_command", 1)
        autonomy = probe.create_publisher(TwistStamped, PREFIX + "/autonomy_cmd_vel", 1)
        feedback = probe.create_publisher(JointState, PREFIX + "/mock_feedback", 1)
        emergency = probe.create_publisher(Bool, PREFIX + "/emergency_stop", 1)
        def receive_status(msg):
            status.update(json.loads(msg.data))
            physical_permissions.append(status["physical_outputs_enabled"])

        status_sub = probe.create_subscription(String, PREFIX + "/status", receive_status, 10)
        output_sub = probe.create_subscription(RoverDriveCommand2027, PREFIX + "/mock_command", lambda m: outputs.append(m), 10)
        mode = probe.create_client(SetDriveMode2027, PREFIX + "/set_mode")
        reset = probe.create_client(Trigger, PREFIX + "/reset_fault")
        mock_angles = [0.0, 0.0]

        def sample_feedback(steering, wheel_speed=0.0):
            msg = JointState(name=JOINTS, position=[0.0] * 4 + list(steering),
                             velocity=[wheel_speed, 0.0, 0.0, 0.0, 0.0, 0.0])
            msg.header.stamp = clock.now().to_msg()
            return msg

        manual_motion = (1.0,) * 4 + (0.0, 0.0)
        auto_motion = (0.216, 0.0)

        def spin(duration, feedback_enabled=True, manual_values=None, auto_values=None):
            next_publish = time.monotonic()
            until = next_publish + duration
            while (now := time.monotonic()) < until:
                # Bound fixture traffic even when queued subscriptions make spin_once return early.
                if now >= next_publish:
                    next_publish = now + 0.02
                    if feedback_enabled:
                        feedback.publish(sample_feedback(mock_angles))
                    if manual_values is not None:
                        msg = RoverDriveCommand2027(**dict(zip(FIELDS, manual_values[:4])),
                            front_left_steering=manual_values[4], front_right_steering=manual_values[5])
                        msg.header.stamp = clock.now().to_msg()
                        manual.publish(msg)
                    if auto_values is not None:
                        msg = TwistStamped()
                        msg.header.stamp = clock.now().to_msg()
                        msg.twist.linear.x, msg.twist.angular.z = auto_values
                        autonomy.publish(msg)
                rclpy.spin_once(probe, timeout_sec=0.02)

        def wait(predicate, **kwargs):
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                spin(0.03, **kwargs)
                if predicate():
                    return
            self.fail(f"ROS condition timed out: status={status}")

        def call(client, request, feedback_enabled=True):
            self.assertTrue(client.wait_for_service(timeout_sec=10))
            future = client.call_async(request)
            deadline = time.monotonic() + 3
            while not future.done() and time.monotonic() < deadline:
                spin(0.02, feedback_enabled=feedback_enabled)
            self.assertTrue(future.done())
            return future.result()

        def wheels():
            return tuple(getattr(outputs[-1], f) for f in FIELDS) if outputs else None

        def fault(name, **kwargs):
            wait(lambda: status.get("fault") == name and status.get("mode") == "DISABLED" and wheels() == (0.0,) * 4, **kwargs)
            self.assertFalse(status["physical_outputs_enabled"])
            print("PASS Stage 1 ROS fault:", name, "mock wheels=", wheels(), flush=True)

        def clear():
            wait(lambda: status.get("feedback_fresh"))
            self.assertTrue(call(reset, Trigger.Request()).success)
            wait(lambda: status.get("fault") == "")

        def assert_zero_output(start):
            self.assertGreater(len(outputs), start)
            for msg in outputs[start:]:
                self.assertEqual(tuple(getattr(msg, f) for f in FIELDS), (0.0,) * 4)

        def assert_feedback_blocks(sample, permits_motion):
            feedback.publish(sample)
            # Held steering identifies the packet without pairing messages across topics.
            wait(lambda: outputs[-1].front_left_steering == sample.position[4], feedback_enabled=False)
            self.assertFalse(permits_motion())
            age_ns = clock.now().nanoseconds - stamp_ns(sample.header)
            self.assertLess(age_ns, LEASE * 1e9, "Feedback expired before the service returned")
            self.assertEqual(wheels(), (0.0,) * 4)

        def check_stop_feedback(delayed, permits_motion):
            assert_feedback_blocks(delayed, permits_motion)
            assert_feedback_blocks(sample_feedback((-0.01, 0.0), wheel_speed=0.1), permits_motion)

        try:
            sys.path.insert(0, os.path.join(get_package_prefix("drivetrain_2027_urc"), "lib", "drivetrain_2027_urc"))
            from dcs_core import LEASE
            from dcs_stage1 import stamp_ns
            malformed = RoverDriveCommand2027()
            malformed.header.stamp.sec = 1
            malformed.header.stamp.nanosec = 1_000_000_000
            self.assertEqual(stamp_ns(malformed.header), 0)
            wait(lambda: status.get("mode") == "DISABLED", feedback_enabled=False)
            start = len(outputs)
            spin(0.2, feedback_enabled=False, manual_values=manual_motion, auto_values=auto_motion)
            self.assertEqual(status["mode"], "DISABLED")
            assert_zero_output(start)
            self.assertFalse(call(mode, SetDriveMode2027.Request(mode=1), feedback_enabled=False).accepted)
            wait(lambda: status.get("feedback_fresh"))
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=1)).accepted)
            wait(lambda: wheels() == (1.0, -1.0, 2.0, -2.0), manual_values=(1.0, -1.0, 2.0, -2.0, 0.2, -0.2))
            print("PASS Stage 1 ROS manual observed mock output", wheels(), flush=True)
            started = time.monotonic()
            fault("COMMAND_TIMEOUT", auto_values=auto_motion)
            print(f"PASS Stage 1 ROS command loss to observed disabled zero={time.monotonic()-started:.3f}s", flush=True)
            spin(0.2, manual_values=(1.0,) * 4 + (0.0, 0.0))
            self.assertEqual(status["mode"], "DISABLED")
            clear()
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=1)).accepted)
            fault("INVALID_OR_STALE_MANUAL", manual_values=(float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0))
            clear()
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=1)).accepted)
            msg = RoverDriveCommand2027(front_left_velocity=1.0)
            msg.header.stamp = clock.now().to_msg()
            msg.header.stamp.sec -= 1
            manual.publish(msg)
            fault("INVALID_OR_STALE_MANUAL")
            clear()
            mock_angles[:] = [0.3, -0.2]
            spin(0.1)
            self.assertFalse(call(mode, SetDriveMode2027.Request(mode=2)).accepted)
            self.assertEqual(status["mode"], "DISABLED")
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=1)).accepted)
            wait(lambda: outputs[-1].front_left_steering == 0.0, manual_values=(0.0,) * 6)
            # Centering must come from a new feedback sample, not the requested angle.
            response = call(mode, SetDriveMode2027.Request(mode=2))
            self.assertFalse(response.accepted, response.reason)
            self.assertEqual(response.current_mode, 0)
            wait(lambda: outputs[-1].front_left_steering == 0.3)
            mock_angles[:] = [0.0, 0.0]
            wait(lambda: outputs[-1].front_left_steering == 0.0)
            response = call(mode, SetDriveMode2027.Request(mode=2))
            self.assertTrue(response.accepted, response.reason)
            wait(lambda: wheels() == (1.0,) * 4, auto_values=(0.108, 0.0))
            print("PASS Stage 1 ROS autonomy v=0.108m/s observed mock output", wheels(), flush=True)
            wrong_frame = TwistStamped()
            wrong_frame.header.stamp = clock.now().to_msg()
            wrong_frame.header.frame_id = "map"
            wrong_frame.twist.linear.x = 0.108
            autonomy.publish(wrong_frame)
            fault("INVALID_OR_STALE_AUTONOMY")
            clear()
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=2)).accepted)
            wait(lambda: wheels() is not None and abs(wheels()[0] + 2.3208333333333333) < 1e-9,
                 auto_values=(0.0, 1.0), manual_values=(4.0,) * 4 + (0.0, 0.0))
            print("PASS Stage 1 ROS yaw=+1rad/s observed mock output", wheels(), "inactive manual ignored", flush=True)
            mock_angles[:] = [0.03, 0.0]
            fault("STEERING_NOT_CENTERED")
            mock_angles[:] = [0.0, 0.0]
            spin(0.1)
            clear()
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=2)).accepted)
            wait(lambda: wheels() == (1.0,) * 4, auto_values=(0.108, 0.0))
            fault("FEEDBACK_TIMEOUT", feedback_enabled=False, auto_values=(0.108, 0.0))
            self.assertFalse(call(reset, Trigger.Request(), feedback_enabled=False).success)
            spin(0.1)
            clear()
            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=1)).accepted)
            wait(lambda: wheels() == (1.0,) * 4, manual_values=manual_motion)
            delayed = sample_feedback((0.01, 0.0))
            emergency.publish(Bool(data=True))
            fault("EMERGENCY_STOP", feedback_enabled=False)
            self.assertFalse(call(reset, Trigger.Request(), feedback_enabled=False).success)
            emergency.publish(Bool(data=False))
            wait(lambda: not status.get("emergency_active"), feedback_enabled=False)
            self.assertEqual(status["fault"], "EMERGENCY_STOP")
            check_stop_feedback(delayed, lambda: call(
                reset, Trigger.Request(), feedback_enabled=False).success)
            clear()
            self.assertEqual(status["mode"], "DISABLED")
            start = len(outputs)
            spin(0.2, manual_values=manual_motion, auto_values=auto_motion)
            assert_zero_output(start)
            self.assertEqual(status["mode"], "DISABLED")

            self.assertTrue(call(mode, SetDriveMode2027.Request(mode=1)).accepted)
            start = len(outputs)
            spin(0.1, auto_values=auto_motion)
            assert_zero_output(start)
            wait(lambda: wheels() == (1.0,) * 4, manual_values=manual_motion)
            for target in (2, 1):
                delayed = sample_feedback((0.01, 0.0))
                response = call(mode, SetDriveMode2027.Request(mode=0), feedback_enabled=False)
                self.assertTrue(response.accepted)
                self.assertEqual(response.current_mode, 0)
                check_stop_feedback(delayed, lambda: call(
                    mode, SetDriveMode2027.Request(mode=target), feedback_enabled=False).accepted)

                if target == 2:
                    old_command = TwistStamped()
                    old_command.twist.linear.x = auto_motion[0]
                    publisher, source, spin_args = autonomy, "AUTONOMY", {"auto_values": auto_motion}
                else:
                    old_command = RoverDriveCommand2027(front_left_velocity=manual_motion[0])
                    publisher, source, spin_args = manual, "MANUAL", {"manual_values": manual_motion}
                old_command.header.stamp = clock.now().to_msg()
                spin(0.1)
                request = SetDriveMode2027.Request(mode=target)
                self.assertTrue(call(mode, request).accepted)
                self.assertEqual(wheels(), (0.0,) * 4)
                start = len(outputs)
                publisher.publish(old_command)
                if target == 2:
                    spin(0.1)
                    self.assertEqual(status.get("mode"), "AUTONOMY")
                    self.assertEqual(status.get("fault"), "")
                    assert_zero_output(start)
                else:
                    fault("INVALID_OR_STALE_MANUAL")
                    clear()
                    self.assertTrue(call(mode, request).accepted)
                speed = 2.0 if target == 2 else 1.0
                wait(lambda: wheels() == (speed,) * 4, **spin_args)
                if target == 2:
                    publisher.publish(old_command)
                    fault("INVALID_OR_STALE_AUTONOMY")
                    clear()
                    self.assertTrue(call(mode, request).accepted)
                    wait(lambda: wheels() == (speed,) * 4, **spin_args)
                print(f"PASS Stage 1 ROS {source} handover requires post-disable feedback and a new command", flush=True)

            publishers = probe.get_publisher_names_and_types_by_node("dcs_stage1_mock_arbiter", "/")
            allowed = {PREFIX + "/mock_command", PREFIX + "/status", "/rosout", "/parameter_events"}
            self.assertTrue({name for name, types in publishers} <= allowed, publishers)
            self.assertTrue(status["feedback_is_mock"])
            self.assertTrue(physical_permissions and all(value is False for value in physical_permissions))
            print("PASS Stage 1 ROS: explicit reset leaves DISABLED; only mock/status/ROS-infrastructure publishers", flush=True)
        finally:
            probe.destroy_node()
            rclpy.try_shutdown()
