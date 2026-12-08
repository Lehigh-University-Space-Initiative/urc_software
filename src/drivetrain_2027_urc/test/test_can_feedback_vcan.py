"""Capture the installed observer's whole lifetime on a dedicated, isolated virtual can0.

The caller creates a private network namespace with no can0 and grants link administration
to this test harness only. Run this file explicitly on a vcan-capable kernel.
"""

import errno
import os
import signal
import socket
import struct
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray


def link(*args):
    subprocess.run(["ip", "link", *args], check=True)


def test_observer_lifetime():
    assert not os.path.exists("/sys/class/net/can0"), "test requires an isolated namespace"
    link("add", "can0", "type", "vcan")
    try:
        link("set", "can0", "up")
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as capture, \
                socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as injector:
            capture.bind(("can0",))
            injector.bind(("can0",))
            capture.settimeout(2)
            marker = struct.pack("=IB3x8s", 0x321, 3, b"ACK")
            injector.send(marker)
            assert capture.recv(16) == marker
            expected = []
            actual = []
            capture.setblocking(False)

            link_down = False

            def drain():
                while True:
                    try:
                        actual.append(capture.recv(16))
                    except BlockingIOError:
                        return
                    except OSError as exc:
                        if not link_down or exc.errno != errno.ENETDOWN:
                            raise
                        # NETDEV_DOWN is delivered once to the still-bound capture socket.
                        continue

            def inject(key, value, length=8):
                packet = struct.pack("=IB3xf4x", key, length, value)
                injector.send(packet)
                expected.append(packet)

            rclpy.init()
            node = rclpy.create_node("can_feedback_probe")
            reports = []
            node.create_subscription(DiagnosticArray, "/drivetrain_2027/can_feedback",
                                     reports.append, 100)
            path = get_package_prefix("drivetrain_2027_urc") + "/lib/drivetrain_2027_urc"
            proc = subprocess.Popen([path + "/can_feedback.py"])

            def until(predicate):
                end = time.monotonic() + 8
                while time.monotonic() < end:
                    assert proc.poll() is None
                    rclpy.spin_once(node, timeout_sec=0.05)
                    drain()
                    while reports:
                        report = reports.pop(0)
                        rows = {s.hardware_id: (s.name, s.message,
                                                {v.key: v.value for v in s.values})
                                for s in report.status}
                        if predicate(rows):
                            return rows
                raise AssertionError("observer never published expected readings")

            try:
                until(lambda r: len(r) == 6 and all(row[1] == "missing" for row in r.values()))
                names = ("left_front_drive", "left_rear_drive", "right_front_drive",
                         "right_rear_drive", "left_front_steer", "right_front_steer")
                for device in range(1, 7):
                    base = 0x82051840 if device <= 4 else 0x82051940
                    inject(base + device, device * -1.5 if device <= 4 else device / 8)
                rows = until(lambda r: len(r) == 6 and all(x[1] == "fresh" for x in r.values()))
                for device, name in enumerate(names, 1):
                    label, _, values = rows[f"can0/{device}"]
                    assert label == name
                    field = "motor_rpm" if device <= 4 else "absolute_revolutions"
                    assert float(values[field]) == (device * -1.5 if device <= 4 else device / 8)
                inject(0x82051945, 0.0, 2)
                rows = until(lambda r: all(row[1] == "stale" for row in r.values()))
                assert rows["can0/5"][2]["absolute_revolutions"] == "0.625"
                inject(0x82051842, 0.0)
                rows = until(lambda r: r["can0/2"][1] == "fresh" and r["can0/1"][1] == "stale")
                assert rows["can0/2"][2]["motor_rpm"] == "0.0"

                # Stop the real reader, wait for the stop, then queue a unique sample.
                proc.send_signal(signal.SIGSTOP)
                _, status = os.waitpid(proc.pid, os.WUNTRACED)
                assert os.WIFSTOPPED(status)
                inject(0x82051841, 77.0)
                time.sleep(1.2)
                proc.send_signal(signal.SIGCONT)
                rows = until(lambda r: r["can0/1"][2].get("motor_rpm") == "77.0")
                assert rows["can0/1"][1] == "stale"
                assert int(rows["can0/1"][2]["age_ns"]) >= 1_000_000_000
                link_down = True
                link("set", "can0", "down")
                until(lambda r: all(x[1] == "missing" and x[2]["interface"] != "up"
                                    for x in r.values()))
                link("set", "can0", "up")
                until(lambda r: all(x[2]["interface"] == "up" for x in r.values()))
                link_down = False
                # The injector also remained bound through the intentional link-down.
                assert injector.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR) in (0, errno.ENETDOWN)
                inject(0x82051946, 0.375)
                until(lambda r: r["can0/6"][1] == "fresh" and
                      r["can0/6"][2]["absolute_revolutions"] == "0.375")
            finally:
                proc.send_signal(signal.SIGCONT)
                proc.send_signal(signal.SIGINT)
                try:
                    code = proc.wait(timeout=5)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
                    node.destroy_node()
                    rclpy.shutdown()
            assert code == 0
            drain()
            assert actual == expected, (actual, expected)
            print(f"Capture saw exactly {len(expected)} injected frames after the marker; "
                  "zero additional CAN frames from startup through shutdown.")
    finally:
        link("del", "can0")
