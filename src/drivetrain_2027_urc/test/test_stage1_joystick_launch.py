"""Exercise the installed JoyMapper, waypoint follower and mock arbiter together."""

import json
import math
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
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.clock import Clock, ClockType
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from std_srvs.srv import Trigger


PREFIX = "/dcs_stage1"
FIELDS = ("front_left_velocity", "rear_left_velocity", "front_right_velocity", "rear_right_velocity")
JOINTS = [field.replace("_velocity", "_wheel_joint") for field in FIELDS] + [
    "front_left_steering_joint", "front_right_steering_joint"]
STOPPED = (0.0,) * 4
HELD = (-0.5, -0.25)
MANUAL_WHEELS = (1.0, 1.0, 2.0, 2.0)
DISABLED, MANUAL, AUTONOMY = (SetDriveMode2027.Request.DISABLED,
                              SetDriveMode2027.Request.MANUAL,
                              SetDriveMode2027.Request.AUTONOMY)


def wheels(frame):
    return tuple(getattr(frame, name) for name in FIELDS)


def stamp_ns(frame):
    return frame.header.stamp.sec * 1_000_000_000 + frame.header.stamp.nanosec


def waypoint_moves(frame):
    return frame.fix_interval > 0 and frame.twist.linear.x > 0.0


@pytest.mark.launch_test
def generate_test_description():
    launch_file = Path(get_package_share_directory("drivetrain_2027_urc")) / "launch"
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file / "stage1_waypoint_mock.launch.py")),
            launch_arguments={"target_lat": "38.001", "target_lon": "-110.0",
                              "with_joystick": "true"}.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestCombinedMock(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.probe = rclpy.create_node("stage1_joystick_test")
        self.addCleanup(self.probe.destroy_node)
        self.clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.joy = [self.probe.create_publisher(Joy, f"{PREFIX}/joy{i}", 10) for i in range(2)]
        self.gps = self.probe.create_publisher(GPSData, PREFIX + "/gps_data", 10)
        self.feedback = self.probe.create_publisher(JointState, PREFIX + "/mock_feedback", 1)
        self.mode = self.probe.create_client(SetDriveMode2027, PREFIX + "/set_mode")
        self.reset = self.probe.create_client(Trigger, PREFIX + "/reset_fault")
        self.manual_frames, self.waypoints, self.output, self.status = [], [], [], []
        self.probe.create_subscription(
            RoverDriveCommand2027, PREFIX + "/manual_command", self.manual_frames.append, 30)
        self.probe.create_subscription(
            WaypointCommand, PREFIX + "/waypoint_command", self.waypoints.append, 30)
        self.probe.create_subscription(
            RoverDriveCommand2027, PREFIX + "/mock_command", self.output.append, 50)
        self.probe.create_subscription(
            String, PREFIX + "/status", lambda msg: self.status.append(json.loads(msg.data)), 50)
        self.axes = (0.0, 0.0)
        self.last_joy = [0, 0]
        self.latitude = 38.0
        self.feedback_wheels = STOPPED
        self.next_tick = 0.0

    def send_joy(self, index, axis):
        msg = Joy(axes=[0.0, axis])
        msg.header.stamp = self.clock.now().to_msg()
        self.joy[index].publish(msg)
        self.last_joy[index] = stamp_ns(msg)

    def sample_feedback(self, speeds, steer=0.0):
        msg = JointState(name=JOINTS, position=[0.0] * 4 + [steer, steer],
                         velocity=list(speeds) + [0.0, 0.0])
        msg.header.stamp = self.clock.now().to_msg()
        return msg

    def tick(self):
        now = time.monotonic()
        if now >= self.next_tick:
            self.next_tick = now + 0.040
            if self.feedback_wheels is not None:
                self.feedback.publish(self.sample_feedback(self.feedback_wheels))
            fix = GPSData(status=1, course=0.0, sats=8)
            fix.header.stamp = self.clock.now().to_msg()
            fix.lla.x, fix.lla.y = self.latitude, -110.0
            self.gps.publish(fix)
            for index, axis in enumerate(self.axes):
                if axis is not None:
                    self.send_joy(index, axis)
        rclpy.spin_once(self.probe, timeout_sec=0.005)

    def wait(self, predicate, description, timeout=4.0):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            self.tick()
            if predicate():
                return
        self.fail(f"Timed out waiting for {description}. Last status: {self.status[-1:]}")

    def observe(self, duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            self.tick()

    def state_is(self, mode, fault=""):
        return self.status and (self.status[-1]["mode"], self.status[-1]["fault"]) == (mode, fault)

    def wheel_is(self, expected):
        return self.output and all(math.isclose(value, target, abs_tol=1e-7)
                                   for value, target in zip(wheels(self.output[-1]), expected))

    def call(self, client, request):
        future = client.call_async(request)
        self.wait(future.done, "service response")
        return future.result()

    def select(self, mode, reason=None):
        response = self.call(self.mode, SetDriveMode2027.Request(mode=mode))
        self.assertEqual(response.accepted, reason is None, response.reason)
        self.assertEqual(response.current_mode, mode if reason is None else DISABLED)
        if reason is not None:
            self.assertIn(reason, response.reason)

    def verify_output_window(self, mode, speeds):
        self.wait(lambda: self.state_is(mode) and self.wheel_is(speeds)
                  and self.output[-1].front_left_steering == self.output[-1].front_right_steering == 0.0,
                  f"{mode} with expected wheels and centered steering")
        output_index, status_index = len(self.output), len(self.status)
        self.observe(0.14)
        self.assertGreater(len(self.output), output_index)
        self.assertGreater(len(self.status), status_index)
        for msg in self.output[output_index:]:
            for actual, expected in zip(wheels(msg), speeds):
                self.assertAlmostEqual(actual, expected, places=7)
            self.assertEqual((msg.front_left_steering, msg.front_right_steering), (0.0, 0.0))
        self.assertTrue(all((state["mode"], state["fault"]) == (mode, "")
                            for state in self.status[status_index:]))

    def check_graph(self):
        self.assertEqual(set(self.probe.get_node_names_and_namespaces()), {
            ("stage1_joystick_test", "/"), ("dcs_stage1_mock_arbiter", "/"),
            ("WaypointFollower", PREFIX), ("joy_mapper", PREFIX),
        })
        expected = {
            ("joy_mapper", PREFIX): {"manual_command": "RoverDriveCommand2027"},
            ("WaypointFollower", PREFIX): {"waypoint_command": "WaypointCommand"},
            ("dcs_stage1_mock_arbiter", "/"): {
                "mock_command": "RoverDriveCommand2027", "status": "String"},
        }
        for node, endpoints in expected.items():
            actual = {name: types for name, types in
                      self.probe.get_publisher_names_and_types_by_node(*node)
                      if name not in ("/rosout", "/parameter_events")}
            self.assertEqual(actual, {
                PREFIX + "/" + name: [
                    ("std_msgs" if name == "status" else "cross_pkg_messages") + "/msg/" + kind]
                for name, kind in endpoints.items()
            })
        inputs = {
            ("joy_mapper", PREFIX): {"joy0", "joy1"},
            ("WaypointFollower", PREFIX): {"gps_data"},
            ("dcs_stage1_mock_arbiter", "/"): {
                "manual_command", "waypoint_command", "mock_feedback", "emergency_stop"},
        }
        for node, endpoints in inputs.items():
            self.assertEqual(
                {name for name, _ in self.probe.get_subscriber_names_and_types_by_node(*node)}
                - {"/parameter_events"},
                {PREFIX + "/" + name for name in endpoints},
            )

    def handoff_feedback(self, target):
        self.feedback_wheels = None
        delayed = self.sample_feedback(STOPPED, steer=0.0078125)
        self.select(DISABLED)
        self.wait(lambda: self.state_is("DISABLED") and self.wheel_is(STOPPED),
                  "stopped output after disabling the previous mode")
        self.feedback.publish(delayed)
        self.wait(lambda: self.output[-1].front_left_steering == 0.0078125,
                  "receipt of the stopped sample stamped before disarm")
        self.select(target, reason="stamped after disarm")
        self.feedback.publish(self.sample_feedback((0.5,) * 4, steer=0.015625))
        self.wait(lambda: self.output[-1].front_left_steering == 0.015625,
                  "receipt of the post-disarm moving sample")
        self.select(target, reason="verify wheels")
        if target == AUTONOMY:
            self.latitude = 38.001
            since = len(self.waypoints)
            self.wait(lambda: any(frame.fix_interval and not waypoint_moves(frame)
                                  for frame in self.waypoints[since:]),
                      "post-disarm waypoint decision with fresh GPS at the target")
        else:
            self.axes = (0.0, 0.0)
            since = len(self.manual_frames)
            self.wait(lambda: any(wheels(frame) == STOPPED for frame in self.manual_frames[since:]),
                      "fresh neutral manual decision")
        self.feedback.publish(self.sample_feedback(STOPPED))
        # In DISABLED, the mock output echoes feedback steering. Its return to
        # zero confirms receipt of the stopped sample after the moving sample.
        self.wait(lambda: self.output[-1].front_left_steering == 0.0,
                  "receipt of fresh stopped and centered mock feedback")
        self.feedback_wheels = STOPPED
        self.select(target)

    def check_dropout(self, missing):
        last_joy = self.last_joy[missing]
        since = len(self.manual_frames)
        self.axes = (None, HELD[1]) if missing == 0 else (HELD[0], None)
        self.wait(lambda: any(wheels(frame) == STOPPED for frame in self.manual_frames[since:])
                  and self.wheel_is(STOPPED) and self.state_is("MANUAL"),
                  f"explicit zero from joy{missing} dropout", timeout=0.45)
        stop = next(frame for frame in self.manual_frames[since:] if wheels(frame) == STOPPED)
        delay = (stamp_ns(stop) - last_joy) / 1e9
        self.assertTrue(0.24 <= delay <= 0.34, delay)
        self.assertEqual(stop.header.frame_id, "base_link")
        print(f"joy{missing} dropout to explicit mapper zero: {delay * 1000:.1f} ms", flush=True)

        self.axes = HELD
        self.verify_output_window("MANUAL", STOPPED)
        self.wait(lambda: self.state_is("DISABLED", "COMMAND_TIMEOUT"),
                  "fault after the mapper stays inhibited")
        self.assertEqual([wheels(frame) for frame in self.manual_frames[since:]
                          if stamp_ns(frame) >= stamp_ns(stop)], [STOPPED])
        self.assertTrue(self.wheel_is(STOPPED))
        self.axes = (0.0, 0.0)
        since = len(self.manual_frames)
        self.wait(lambda: any(wheels(frame) == STOPPED for frame in self.manual_frames[since:]),
                  "fresh neutral from both sticks after held reconnect")
        self.assertTrue(self.state_is("DISABLED", "COMMAND_TIMEOUT"))
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.wait(lambda: self.state_is("DISABLED") and self.wheel_is(STOPPED),
                  "reset without automatic mode selection")
        self.select(MANUAL)
        self.axes = HELD
        self.wait(lambda: self.state_is("MANUAL") and self.wheel_is(MANUAL_WHEELS),
                  "manual motion after reset, reselect and new deflection")

    def check_mapper_loss(self, pid):
        # Send exactly one distinctive last request. Observing these wheel values
        # on mock_command proves the arbiter accepted that source frame.
        self.axes = (None, None)
        self.send_joy(1, -0.375)
        self.wait(lambda: self.wheel_is((1.5, 1.5, 2.0, 2.0)),
                  "fresh left-stick input before the final request", timeout=0.10)
        source_index, output_index = len(self.manual_frames), len(self.output)
        sentinel = (1.5, 1.5, 3.0, 3.0)
        self.send_joy(0, -0.75)
        self.wait(lambda: any(wheels(frame) == sentinel for frame in self.manual_frames[source_index:])
                  and self.wheel_is(sentinel) and self.state_is("MANUAL"),
                  "distinct final accepted manual frame", timeout=0.14)
        last_frame = self.manual_frames[-1]
        self.assertEqual(wheels(last_frame), sentinel)
        last_stamp = stamp_ns(last_frame)
        self.assertEqual(last_frame.header.frame_id, "base_link")
        active_output = next(frame for frame in self.output[output_index:] if wheels(frame) == sentinel)
        self.assertGreaterEqual(stamp_ns(active_output), last_stamp)

        os.kill(pid, signal.SIGKILL)
        self.axes = HELD
        self.wait(lambda: self.wheel_is(STOPPED) and self.state_is("DISABLED", "COMMAND_TIMEOUT")
                  and self.status[-1]["feedback_fresh"],
                  "manual command timeout with fresh waypoint traffic and feedback", timeout=0.8)
        first_zero = next(frame for frame in self.output[output_index:]
                          if wheels(frame) == STOPPED and stamp_ns(frame) > stamp_ns(active_output))
        delay = (stamp_ns(first_zero) - last_stamp) / 1e9
        self.assertTrue(0.495 <= delay <= 0.63, delay)
        self.wait(lambda: stamp_ns(self.waypoints[-1]) > stamp_ns(first_zero),
                  "waypoint traffic spanning the full manual timeout")
        self.assertEqual([frame for frame in self.manual_frames[source_index:]
                          if stamp_ns(frame) >= last_stamp], [last_frame])
        last_nonzero = max(stamp_ns(frame) for frame in self.output[output_index:]
                           if wheels(frame) == sentinel)
        self.assertLess(stamp_ns(first_zero) - last_nonzero, 120_000_000)
        for frame in self.output[output_index:]:
            if stamp_ns(frame) >= stamp_ns(active_output):
                expected = sentinel if stamp_ns(frame) < stamp_ns(first_zero) else STOPPED
                self.assertEqual(wheels(frame), expected)
                self.assertEqual((frame.front_left_steering, frame.front_right_steering), (0.0, 0.0))
        traffic = [frame for frame in self.waypoints if last_stamp < stamp_ns(frame) < stamp_ns(first_zero)]
        self.assertGreaterEqual(len(traffic), 3)
        self.assertTrue(all(waypoint_moves(frame) for frame in traffic))
        self.assertGreater(stamp_ns(traffic[-1]) - last_stamp, 350_000_000)
        print(f"Mapper process loss to timeout zero from last accepted request: "
              f"{delay * 1000:.1f} ms with {len(traffic)} live waypoint decisions", flush=True)

    def check_captured_requests(self, manual_frame, waypoint_frame):
        lib = Path(get_package_prefix("drivetrain_2027_urc")) / "lib" / "drivetrain_2027_urc"
        with patch.object(sys, "path", [str(lib), *sys.path]):
            from dcs_core import Arbiter, Mode
            from dcs_stage1 import Stage1

        # Replay unchanged real frames through the ROS adapter with a controlled
        # policy clock, avoiding races with their live publishers during handoff.
        for frame, mode, deliver in ((manual_frame, Mode.MANUAL, Stage1.manual),
                                     (waypoint_frame, Mode.AUTONOMY, Stage1.autonomy)):
            generated = stamp_ns(frame)
            clock = SimpleNamespace(mono=0.0, ns=generated + 1_000_000)
            is_waypoint = mode == Mode.AUTONOMY
            policy = Arbiter(lambda: clock.mono, lambda: clock.ns, require_waypoint_gps=is_waypoint,
                             allow_manual_pre_enable_discard=True)
            adapter = SimpleNamespace(policy=policy, publish=lambda: None)
            if is_waypoint:
                deliver(adapter, frame)  # Observe healthy GPS before selecting AUTONOMY.
            self.assertTrue(policy.feedback(STOPPED, (0.0, 0.0), clock.ns))
            self.assertTrue(policy.request_mode(mode)[0])
            deadline = policy.command_deadline
            deliver(adapter, frame)
            self.assertEqual(policy.poll().wheels, STOPPED)
            self.assertEqual((policy.mode, policy.fault), (mode, ""))
            self.assertEqual(policy.command_deadline, deadline)

        for age_ms in (499, 500):
            with self.subTest(manual_frame_age_ms=age_ms):
                generated = stamp_ns(manual_frame)
                clock = SimpleNamespace(mono=0.0, ns=generated - 1_000_000)
                policy = Arbiter(lambda: clock.mono, lambda: clock.ns,
                                 allow_manual_pre_enable_discard=True)
                self.assertTrue(policy.feedback(STOPPED, (0.0, 0.0), clock.ns))
                self.assertTrue(policy.request_mode(Mode.MANUAL)[0])
                clock.mono, clock.ns = 0.1, generated + age_ms * 1_000_000
                self.assertTrue(policy.feedback(STOPPED, (0.0, 0.0), clock.ns))
                Stage1.manual(SimpleNamespace(policy=policy, publish=lambda: None), manual_frame)
                if age_ms == 499:
                    self.assertEqual(policy.poll().wheels, MANUAL_WHEELS)
                    self.assertAlmostEqual(policy.command_deadline, 0.101)
                    clock.mono = policy.command_deadline
                    self.assertEqual(policy.poll().wheels, STOPPED)
                    self.assertEqual(policy.fault, "COMMAND_TIMEOUT")
                else:
                    self.assertEqual(policy.poll().wheels, STOPPED)
                    self.assertEqual((policy.mode, policy.fault),
                                     (Mode.DISABLED, "INVALID_OR_STALE_MANUAL"))

    def test_selected_sources_handoffs_and_loss(self, proc_info):
        proc_info.assertWaitForStartup(process="JoyMapper_node", timeout=5)
        mapper = proc_info["JoyMapper_node"]
        self.wait(lambda: self.mode.service_is_ready() and self.reset.service_is_ready()
                  and all(p.get_subscription_count() == 1 for p in self.joy)
                  and self.state_is("DISABLED") and self.status[-1]["feedback_fresh"]
                  and self.wheel_is(STOPPED) and self.manual_frames and self.waypoints
                  and waypoint_moves(self.waypoints[-1]), "all mock sources healthy at startup")
        self.check_graph()
        parameters = self.probe.create_client(GetParameters, "/dcs_stage1_mock_arbiter/get_parameters")
        self.wait(parameters.service_is_ready, "arbiter parameter service")
        modes = self.call(parameters, GetParameters.Request(
            names=["require_waypoint_gps", "allow_manual_pre_enable_discard"]))
        self.assertEqual([value.bool_value for value in modes.values], [True, True])
        self.axes = HELD
        self.wait(lambda: wheels(self.manual_frames[-1]) == MANUAL_WHEELS,
                  "asymmetric manual request while disabled")
        manual_frame, waypoint_frame = self.manual_frames[-1], self.waypoints[-1]
        self.assertTrue(waypoint_moves(waypoint_frame))
        self.assertEqual(manual_frame.header.frame_id, "base_link")
        self.assertEqual((manual_frame.front_left_steering, manual_frame.front_right_steering),
                         (0.0, 0.0))
        self.assertTrue(0 <= self.clock.now().nanoseconds - stamp_ns(manual_frame) < 500_000_000)
        self.verify_output_window("DISABLED", STOPPED)
        self.select(MANUAL)
        self.wait(lambda: self.state_is("MANUAL") and self.wheel_is(MANUAL_WHEELS),
                  "selected manual output with waypoint traffic")
        self.verify_output_window("MANUAL", MANUAL_WHEELS)

        self.handoff_feedback(AUTONOMY)
        self.verify_output_window("AUTONOMY", STOPPED)
        self.latitude = 38.0
        auto_wheels = (0.6 / 0.108,) * 4
        self.wait(lambda: self.state_is("AUTONOMY") and self.wheel_is(auto_wheels),
                  "new waypoint command after MANUAL to AUTONOMY")
        self.verify_output_window("AUTONOMY", auto_wheels)
        self.check_graph()

        self.handoff_feedback(MANUAL)
        self.verify_output_window("MANUAL", STOPPED)
        self.axes = HELD
        self.wait(lambda: self.state_is("MANUAL") and self.wheel_is(MANUAL_WHEELS),
                  "new manual command after AUTONOMY to MANUAL")
        self.verify_output_window("MANUAL", MANUAL_WHEELS)

        for missing in (0, 1):
            with self.subTest(missing_joystick=missing):
                self.check_dropout(missing)
        self.check_mapper_loss(mapper.pid)
        proc_info.assertWaitForShutdown(process="JoyMapper_node", timeout=5)
        self.assertTrue(all(state["feedback_is_mock"] is True
                            and state["physical_outputs_enabled"] is False for state in self.status))
        self.check_captured_requests(manual_frame, waypoint_frame)
