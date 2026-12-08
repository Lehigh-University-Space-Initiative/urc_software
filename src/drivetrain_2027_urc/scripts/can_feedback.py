#!/usr/bin/env python3
"""Opt-in driveline Pi observer for can0. Publishes /drivetrain_2027/can_feedback only."""

import fcntl
import socket
import struct
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.clock import Clock, ClockType

from can_feedback_core import CAN_FRAME, EFF, EFF_MASK, RTR, SIGNALS, Readings

# Linux SocketCAN ABI on the rover's 64-bit Linux image.
SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
TIMESPEC = struct.Struct("@ll")
SIOCGIFFLAGS = 0x8913
IFF_UP = 1
INTERFACE = "can0"


class Observer(Node):
    """Read a bounded batch each tick so a busy bus cannot starve publication."""

    def __init__(self):
        super().__init__("can_feedback")
        self.publisher = self.create_publisher(DiagnosticArray, "/drivetrain_2027/can_feedback", 1)
        self.readings = Readings()
        self.receiver = None
        self.clock_offset = None
        self.create_timer(0.1, self.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def close_receiver(self):
        if self.receiver is not None:
            self.receiver.close()
            self.receiver = None

    def sample_clocks(self):
        # Sample monotonic first so a scheduling pause cannot make a frame younger.
        mono = time.monotonic_ns()
        real = time.time_ns()
        # Bracket the realtime sample: preemption widens the possible offset range.
        low, high = real - time.monotonic_ns(), real - mono
        previous = self.clock_offset
        self.clock_offset = (low, high)
        if previous is not None and (low > previous[1] + 1_000_000
                                     or high < previous[0] - 1_000_000):
            # Closing discards frames queued across an ambiguous wall-clock step.
            raise OSError("receive timestamp clock changed")
        return real, mono

    def open_receiver(self):
        self.receiver = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        filters = b"".join(struct.pack("=II", key, EFF | RTR | EFF_MASK) for key in SIGNALS)
        self.receiver.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        self.receiver.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        self.receiver.setblocking(False)
        self.receiver.bind((INTERFACE,))

    def receive_batch(self):
        self.sample_clocks()
        if self.receiver is None:
            self.open_receiver()
        flags = fcntl.ioctl(self.receiver, SIOCGIFFLAGS, struct.pack("16s24x", INTERFACE.encode()))
        if not struct.unpack_from("@H", flags, 16)[0] & IFF_UP:
            raise OSError("can0 is down")
        for _ in range(128):
            try:
                data, ancillary, flags, _ = self.receiver.recvmsg(
                    CAN_FRAME.size, socket.CMSG_SPACE(TIMESPEC.size))
            except BlockingIOError:
                break
            if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                continue
            for level, kind, stamp in ancillary:
                if ((level, kind) == (socket.SOL_SOCKET, SO_TIMESTAMPNS)
                        and len(stamp) == TIMESPEC.size):
                    seconds, nanos = TIMESPEC.unpack(stamp)
                    self.readings.receive(data, seconds * 10**9 + nanos,
                                          *self.sample_clocks())

    def poll(self):
        link = "up"
        try:
            self.receive_batch()
        except OSError as exc:
            link = str(exc)
            self.close_receiver()
            self.readings = Readings()

        report = DiagnosticArray()
        report.header.stamp = self.get_clock().now().to_msg()
        now = time.monotonic_ns()
        for key, (device, name, unit) in SIGNALS.items():
            state, value, age = self.readings.reading(key, now)
            status = DiagnosticStatus(name=name, hardware_id=f"can0/{device}", message=state)
            status.level = DiagnosticStatus.OK if state == "fresh" else DiagnosticStatus.STALE
            status.values = [KeyValue(key="interface", value=link)]
            if value is not None:
                status.values.extend([KeyValue(key=unit, value=str(value)),
                                      KeyValue(key="age_ns", value=str(age))])
            report.status.append(status)
        self.publisher.publish(report)


def main():
    rclpy.init()
    observer = Observer()
    try:
        rclpy.spin(observer)
    except KeyboardInterrupt:
        pass
    finally:
        observer.close_receiver()
        observer.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
