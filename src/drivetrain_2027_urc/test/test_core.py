"""Deterministic mock-hardware policy tests; no ROS or physical transport."""
from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from dcs_core import Arbiter, Command, Mode, STEERING_LIMIT, skid_steer


class Clock:
    def __init__(self):
        self.mono = 0.0
        self.ns = 1_000_000_000_000

    def advance(self, seconds):
        self.mono += seconds
        self.ns += round(seconds * 1e9)

    def stamp(self):
        self.advance(0.001)
        return self.ns


class TestKinematics(unittest.TestCase):
    def test_straight_and_reverse(self):
        self.assertEqual(skid_steer(0.108, 0).wheels, (1.0,) * 4)
        self.assertEqual(skid_steer(-0.108, 0).wheels, (-1.0,) * 4)

    def test_yaw_sign_and_half_track(self):
        command = skid_steer(0, 1.0)
        for value in command.wheels[:2]:
            self.assertAlmostEqual(value, -2.3208333333333333)
        for value in command.wheels[2:]:
            self.assertAlmostEqual(value, 2.3208333333333333)
        self.assertEqual(command.steering, (0.0, 0.0))

    def test_combined_motion(self):
        c = skid_steer(0.108, 0.2)
        self.assertAlmostEqual(c.wheels[0], (0.108 - 0.2 * 0.5013 / 2) / 0.108)
        self.assertAlmostEqual(c.wheels[2], (0.108 + 0.2 * 0.5013 / 2) / 0.108)

    def test_nonfinite(self):
        for v in [float("nan"), float("inf"), -float("inf")]:
            with self.assertRaises(ValueError):
                skid_steer(v, 0)


class TestPolicy(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.policy = Arbiter(lambda: self.clock.mono, lambda: self.clock.ns)

    def feedback(self, wheels=(0.0,) * 4, steering=(0.0, 0.0)):
        return self.policy.feedback(wheels, steering, self.clock.stamp())

    def arm(self, mode=Mode.MANUAL):
        self.feedback()
        self.assertTrue(self.policy.request_mode(mode)[0])

    def manual(self, wheels=(1.0,) * 4, steering=(0.0, 0.0), stamp=None):
        return self.policy.manual(Command(wheels, steering), self.clock.stamp() if stamp is None else stamp)

    def autonomy(self, speed=0.108, stamp=None):
        return self.policy.autonomy((speed, 0, 0), (0, 0, 0),
                                    self.clock.stamp() if stamp is None else stamp)

    def advance_feedback(self, duration):
        steps = math.ceil(duration / 0.1)
        for _ in range(steps):
            self.clock.advance(duration / steps)
            self.feedback()

    def assert_disarmed(self, reason=None):
        self.policy.poll()  # Advance the control tick after the injected clock change.
        self.assertEqual(self.policy.mode, Mode.DISABLED)
        self.assertEqual(self.policy.poll().wheels, (0.0,) * 4)
        self.assertFalse(self.policy.status()["physical_outputs_enabled"])
        if reason is not None:
            self.assertEqual(self.policy.fault, reason)

    def test_startup_disabled_no_feedback(self):
        self.assert_disarmed()
        self.assertFalse(self.manual())
        self.assertFalse(self.policy.request_mode(Mode.MANUAL)[0])
        self.assert_disarmed()

    def test_manual_independent_fields(self):
        self.arm()
        self.assertTrue(self.manual((1, -1, 2, -2), (0.3, -0.4)))
        self.assertEqual(self.policy.poll(), Command((1, -1, 2, -2), (0.3, -0.4)))

    def test_steering_exact_limits(self):
        self.arm()
        self.assertTrue(self.manual(steering=(STEERING_LIMIT, -STEERING_LIMIT)))

    def test_steering_outside_limit(self):
        self.arm()
        self.assertFalse(self.manual(steering=(STEERING_LIMIT + 1e-6, 0)))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_nonfinite_manual_values(self):
        self.arm()
        self.assertFalse(self.manual((1, float("nan"), 1, 1)))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_manual_speed_limit(self):
        self.arm()
        self.assertFalse(self.manual((6.0001, 0, 0, 0)))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_command_loss_latches(self):
        self.arm()
        self.manual()
        self.advance_feedback(0.51)
        self.assert_disarmed("COMMAND_TIMEOUT")
        self.assertFalse(self.manual())

    def test_enable_without_command_expires(self):
        self.arm()
        self.advance_feedback(0.51)
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_feedback_loss(self):
        self.arm()
        self.manual()
        self.clock.advance(0.501)
        self.assert_disarmed("FEEDBACK_TIMEOUT")

    def test_late_feedback_cannot_hide_expiration(self):
        self.arm()
        self.manual()
        self.clock.advance(0.501)
        self.feedback()
        self.assert_disarmed("FEEDBACK_TIMEOUT")

    def test_inactive_source_cannot_renew_lease(self):
        self.arm()
        self.manual()
        for _ in range(6):
            self.clock.advance(0.1)
            self.feedback()
            self.policy.autonomy((0.108, 0, 0), (0, 0, 0), self.clock.stamp())
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_output_poll_cannot_renew_lease(self):
        self.arm()
        self.manual()
        for _ in range(6):
            self.clock.advance(0.1)
            self.feedback()
            self.policy.poll()
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_zero_future_and_old_headers(self):
        self.arm()
        self.assertFalse(self.manual(stamp=0))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")
        for stamp in [self.clock.ns + 1, self.clock.ns - 600_000_000]:
            self.feedback()
            self.policy.reset_fault()
            self.policy.request_mode(Mode.MANUAL)
            self.assertFalse(self.manual(stamp=stamp))
            self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_duplicate_stamp_rejected(self):
        self.arm()
        stamp = self.clock.stamp()
        self.assertTrue(self.manual(stamp=stamp))
        self.clock.advance(0.1)
        self.assertFalse(self.manual(stamp=stamp))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_delayed_command_only_gets_remaining_budget(self):
        self.arm()
        old = self.clock.stamp()
        self.clock.advance(0.4)
        self.feedback()
        self.assertTrue(self.manual(stamp=old))
        self.clock.advance(0.11)
        self.feedback()
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_pretransition_command_rejected(self):
        self.feedback()
        stamp = self.clock.ns
        self.policy.request_mode(Mode.MANUAL)
        self.assertFalse(self.manual(stamp=stamp))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_opt_in_discards_unseen_pre_enable_manual_until_first_new_command(self):
        self.policy.allow_manual_pre_enable_discard = True
        self.arm()
        self.assertTrue(self.manual())
        last_accepted = self.policy.last_stamp["manual"]
        self.assertTrue(self.policy.request_mode(Mode.DISABLED)[0])
        queued = self.clock.stamp()
        self.arm()
        deadline = self.policy.command_deadline
        for stamp in (queued, self.policy.mode_epoch):
            self.assertFalse(self.manual(stamp=stamp))
            self.assertEqual((self.policy.mode, self.policy.fault), (Mode.MANUAL, ""))
            self.assertEqual(self.policy.poll().wheels, (0.0,) * 4)
            self.assertEqual(self.policy.last_stamp["manual"], last_accepted)
            self.assertEqual(self.policy.command_deadline, deadline)

        self.assertTrue(self.manual())
        self.assertEqual(self.policy.poll().wheels, (1.0,) * 4)
        self.assertFalse(self.manual(stamp=queued))
        self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_opt_in_pre_enable_manual_still_faults_on_replay_or_bad_packet(self):
        self.policy.allow_manual_pre_enable_discard = True
        self.arm()
        self.assertTrue(self.manual())
        last_accepted = self.policy.last_stamp["manual"]
        for prior_stamp, wheels in (
                (last_accepted, (1.0,) * 4),
                (last_accepted - 1, (1.0,) * 4),
                (None, (float("nan"),) * 4),
                (0, (1.0,) * 4)):
            with self.subTest(stamp=prior_stamp, wheels=wheels):
                self.assertTrue(self.policy.request_mode(Mode.DISABLED)[0])
                queued = self.clock.stamp() if prior_stamp is None else prior_stamp
                self.feedback()
                self.assertTrue(self.policy.reset_fault()[0])
                self.arm()
                self.assertFalse(self.manual(wheels, stamp=queued))
                self.assert_disarmed("INVALID_OR_STALE_MANUAL")

    def test_opt_in_pre_enable_manual_cannot_extend_startup_lease(self):
        self.policy.allow_manual_pre_enable_discard = True
        queued = self.clock.stamp()
        self.clock.advance(0.6)  # Even an expired pre-enable frame cannot influence output.
        self.arm()
        deadline = self.policy.command_deadline
        for _ in range(4):
            self.clock.advance(0.1)
            self.feedback()
            self.assertFalse(self.manual(stamp=queued))
            self.assertEqual((self.policy.mode, self.policy.fault), (Mode.MANUAL, ""))
            self.assertEqual(self.policy.command_deadline, deadline)
        self.clock.advance(deadline - self.clock.mono)
        self.assertTrue(self.policy.feedback_fresh())
        self.assertFalse(self.manual(stamp=queued))
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_pre_enable_autonomy_is_ignored_until_first_new_command(self):
        expired_stamp = self.clock.stamp()
        self.clock.advance(0.6)
        pre_enable_stamp = self.clock.stamp()
        self.arm(Mode.AUTONOMY)
        initial_deadline = self.policy.command_deadline
        for stamp in (pre_enable_stamp, expired_stamp, self.policy.mode_epoch):
            with self.subTest(stamp=stamp):
                self.assertFalse(self.autonomy(stamp=stamp))
                command, status = self.policy.snapshot()
                self.assertEqual(command.wheels, (0.0,) * 4)
                self.assertEqual(status["mode"], "AUTONOMY")
                self.assertEqual(status["fault"], "")
                self.assertEqual(self.policy.command_deadline, initial_deadline)
                self.assertEqual(self.policy.last_stamp["autonomy"], 0)
        self.assertTrue(self.autonomy())
        self.assertEqual(self.policy.poll().wheels, (1.0,) * 4)

    def test_malformed_pre_enable_autonomy_still_faults(self):
        pre_enable_stamp = self.clock.stamp()
        self.arm(Mode.AUTONOMY)
        # The body axes are legal, but this speed exceeds the wheel envelope.
        self.assertFalse(self.autonomy(speed=1.0, stamp=pre_enable_stamp))
        self.assert_disarmed("INVALID_OR_STALE_AUTONOMY")

    def test_invalid_autonomy_stamps_fault_while_waiting_for_first_command(self):
        for stamp in (0, -1, self.clock.ns + 1_000_000_000):
            with self.subTest(stamp=stamp):
                self.arm(Mode.AUTONOMY)
                self.assertFalse(self.autonomy(stamp=stamp))
                self.assert_disarmed("INVALID_OR_STALE_AUTONOMY")
                self.feedback()
                self.assertTrue(self.policy.reset_fault()[0])

    def test_pre_enable_packets_cannot_extend_autonomy_startup_lease(self):
        pre_enable_stamp = self.clock.stamp()
        self.arm(Mode.AUTONOMY)
        initial_deadline = self.policy.command_deadline
        for _ in range(4):
            self.clock.advance(0.1)
            self.feedback()
            self.assertFalse(self.autonomy(stamp=pre_enable_stamp))
            self.assertEqual(self.policy.command_deadline, initial_deadline)
        self.clock.advance(initial_deadline - self.clock.mono)
        self.assertTrue(self.policy.feedback_fresh())
        self.assertFalse(self.autonomy(stamp=pre_enable_stamp))
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_pre_enable_autonomy_replay_faults_after_first_new_command(self):
        pre_enable_stamp = self.clock.stamp()
        self.arm(Mode.AUTONOMY)
        self.assertTrue(self.autonomy())
        self.assertEqual(self.policy.poll().wheels, (1.0,) * 4)
        self.assertFalse(self.autonomy(stamp=pre_enable_stamp))
        self.assert_disarmed("INVALID_OR_STALE_AUTONOMY")

    def test_pre_enable_autonomy_is_ignored_again_after_reselection(self):
        self.arm(Mode.AUTONOMY)
        self.assertTrue(self.autonomy())
        previous_stamp = self.policy.last_stamp["autonomy"]
        pre_enable_stamp = self.clock.stamp()
        self.assertTrue(self.policy.request_mode(Mode.DISABLED)[0])
        self.arm(Mode.AUTONOMY)
        deadline = self.policy.command_deadline
        self.assertFalse(self.autonomy(stamp=pre_enable_stamp))
        self.assertEqual(self.policy.mode, Mode.AUTONOMY)
        self.assertEqual(self.policy.fault, "")
        self.assertEqual(self.policy.poll().wheels, (0.0,) * 4)
        self.assertEqual(self.policy.last_stamp["autonomy"], previous_stamp)
        self.assertEqual(self.policy.command_deadline, deadline)
        self.assertTrue(self.autonomy())

    def test_out_of_order_post_enable_autonomy_still_faults(self):
        self.arm(Mode.AUTONOMY)
        earlier_stamp = self.clock.stamp()
        self.assertTrue(self.autonomy())
        self.assertGreater(earlier_stamp, self.policy.mode_epoch)
        self.assertFalse(self.autonomy(stamp=earlier_stamp))
        self.assert_disarmed("INVALID_OR_STALE_AUTONOMY")

    def test_expired_post_enable_autonomy_still_faults(self):
        for already_driving in (False, True):
            with self.subTest(already_driving=already_driving):
                self.arm(Mode.AUTONOMY)
                if already_driving:
                    self.assertTrue(self.autonomy())
                delayed_stamp = self.clock.stamp()
                # Isolate header age from monotonic lease expiry and source ordering.
                self.clock.ns = delayed_stamp + 500_000_000
                self.assertGreater(delayed_stamp, self.policy.mode_epoch)
                self.assertGreater(delayed_stamp, self.policy.last_stamp["autonomy"])
                self.assertEqual(self.policy.status()["mode"], "AUTONOMY")
                self.assertFalse(self.autonomy(stamp=delayed_stamp))
                self.assert_disarmed("INVALID_OR_STALE_AUTONOMY")
                self.feedback()
                self.assertTrue(self.policy.reset_fault()[0])

    def test_same_mode_does_not_renew_lease(self):
        self.arm()
        self.manual()
        for _ in range(6):
            self.clock.advance(0.1)
            self.feedback()
            self.policy.request_mode(Mode.MANUAL)
        self.assert_disarmed("COMMAND_TIMEOUT")

    def test_transition_stops_and_discards_command(self):
        self.arm()
        self.manual()
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assert_disarmed()
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.feedback()
        self.assertTrue(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assertEqual(self.policy.poll().wheels, (0.0,) * 4)

    def test_enable_requires_stopped_feedback_stamped_after_disable(self):
        self.arm()
        self.assertTrue(self.manual())
        old_stamp = self.clock.stamp()
        self.clock.advance(0.01)
        self.assertTrue(self.policy.request_mode(Mode.DISABLED)[0])
        self.assertTrue(self.policy.feedback((0.0,) * 4, (0.0,) * 2, old_stamp))
        self.assertTrue(self.policy.feedback_fresh())
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.feedback(wheels=(0.1, 0.0, 0.0, 0.0))
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assert_disarmed()

        self.feedback()
        self.clock.advance(0.01)
        self.assertTrue(self.policy.request_mode(Mode.DISABLED)[0])
        self.assertTrue(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assertEqual(self.policy.poll().wheels, (0.0,) * 4)
        self.assertTrue(self.policy.autonomy((0.108, 0, 0), (0, 0, 0), self.clock.stamp()))
        self.assertEqual(self.policy.poll().wheels, (1.0,) * 4)

    def test_measured_motion_blocks_enable(self):
        self.feedback(wheels=(0.1, 0, 0, 0))
        self.assertFalse(self.policy.request_mode(Mode.MANUAL)[0])
        self.assert_disarmed()

    def test_autonomy_requires_center_feedback(self):
        self.feedback(steering=(0.3, -0.2))
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assert_disarmed()
        self.assertEqual(self.policy.poll().steering, (0.3, -0.2))
        self.feedback()
        self.assertTrue(self.policy.request_mode(Mode.AUTONOMY)[0])

    def test_autonomy_output_and_wrong_axes(self):
        self.arm(Mode.AUTONOMY)
        self.assertTrue(self.policy.autonomy((0.108, 0, 0), (0, 0, 0), self.clock.stamp()))
        self.assertEqual(self.policy.poll(), Command((1.0,) * 4))
        self.assertFalse(self.policy.autonomy((0, 0, 0), (0, 1, 0), self.clock.stamp()))
        self.assert_disarmed("INVALID_AUTONOMY_AXES")

    def test_autonomy_speed_overflow_rejected(self):
        self.arm(Mode.AUTONOMY)
        self.assertFalse(self.policy.autonomy((1e308, 0, 0), (0, 0, 0), self.clock.stamp()))
        self.assert_disarmed("INVALID_OR_STALE_AUTONOMY")

    def test_center_loss_during_autonomy_faults(self):
        self.arm(Mode.AUTONOMY)
        self.feedback(steering=(0.021, 0))
        self.assert_disarmed("STEERING_NOT_CENTERED")
        self.assertEqual(self.policy.poll().steering, (0.021, 0))

    def test_invalid_feedback_requires_new_valid_sample(self):
        self.arm()
        self.feedback(steering=(2, 0))
        self.assert_disarmed("INVALID_OR_STALE_FEEDBACK")
        self.assertFalse(self.policy.reset_fault()[0])
        self.feedback()
        self.assertTrue(self.policy.reset_fault()[0])
        self.assert_disarmed()

    def test_emergency_deassertion_does_not_rearm(self):
        self.arm()
        self.manual()
        old_stamp = self.clock.stamp()
        self.clock.advance(0.01)
        self.policy.emergency_stop(True)
        self.assert_disarmed("EMERGENCY_STOP")
        self.assertFalse(self.policy.reset_fault()[0])
        self.policy.emergency_stop(False)
        self.assert_disarmed("EMERGENCY_STOP")

        self.assertTrue(self.policy.feedback((0.0,) * 4, (0.0,) * 2, old_stamp))
        self.assertTrue(self.policy.feedback_fresh())
        self.assertFalse(self.policy.reset_fault()[0])
        self.feedback(wheels=(0.1, 0.0, 0.0, 0.0))
        self.assertFalse(self.policy.reset_fault()[0])

        self.feedback()
        self.assertTrue(self.policy.reset_fault()[0])
        self.assert_disarmed()
        self.assertFalse(self.manual())
        self.assertTrue(self.policy.request_mode(Mode.MANUAL)[0])
        self.assertFalse(self.policy.autonomy((0.108, 0, 0), (0, 0, 0), self.clock.stamp()))
        self.assertEqual(self.policy.poll().wheels, (0.0,) * 4)
        self.assertTrue(self.manual())
        self.assertEqual(self.policy.poll().wheels, (1.0,) * 4)

    def test_first_fault_while_disabled_requires_new_feedback(self):
        self.feedback()
        self.clock.advance(0.01)
        self.policy.emergency_stop(True)
        self.policy.emergency_stop(False)
        self.assertFalse(self.policy.reset_fault()[0])
        self.feedback()
        self.clock.advance(0.01)
        self.policy.trip("SECOND_FAULT")
        self.assert_disarmed("EMERGENCY_STOP")
        self.assertTrue(self.policy.reset_fault()[0])
        self.assert_disarmed()

    def test_invalid_mode(self):
        self.arm()
        self.assertFalse(self.policy.request_mode(99)[0])
        self.assert_disarmed("INVALID_MODE")

    def test_waypoint_enable_requires_fresh_post_disarm_evidence(self):
        self.policy = Arbiter(lambda: self.clock.mono, lambda: self.clock.ns,
                              require_waypoint_gps=True)

        def waypoint(interval, stamp=None):
            return self.policy.autonomy((0.108, 0, 0), (0, 0, 0),
                                        self.clock.stamp() if stamp is None else stamp, interval)

        self.feedback()
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        waypoint(71)
        self.advance_feedback(0.51)
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        old = self.clock.stamp()
        waypoint(71)
        self.assertTrue(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assertFalse(waypoint(0, old))
        self.assertEqual((self.policy.mode, self.policy.fault), (Mode.AUTONOMY, ""))
        self.assertTrue(waypoint(71))
        self.assertFalse(waypoint(72))
        self.assert_disarmed("GPS_LOSS")
        self.feedback()
        self.assertTrue(self.policy.reset_fault()[0])
        self.assertFalse(self.policy.request_mode(Mode.AUTONOMY)[0])
        self.assertTrue(self.policy.request_mode(Mode.MANUAL)[0])

    def test_wall_clock_jump_cannot_extend_existing_lease(self):
        self.arm()
        self.manual()
        deadline = self.policy.command_deadline
        self.clock.ns -= 10_000_000_000
        self.assertEqual(self.policy.command_deadline, deadline)
        self.clock.mono += 0.6
        self.assert_disarmed("FEEDBACK_TIMEOUT")


if __name__ == "__main__":
    unittest.main(verbosity=2)
