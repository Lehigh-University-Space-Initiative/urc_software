"""Decode receive-only SPARK MAX feedback for the bus-0 2027 drivetrain observer."""

import math
import struct

EFF = 0x80000000
RTR = 0x40000000
EFF_MASK = 0x1fffffff
# System: these are the legacy firmware status layouts documented in CANDriver.h.
SIGNALS = {
    EFF | (0x02051840 + i): (i, name, "motor_rpm")
    for i, name in enumerate(("left_front_drive", "left_rear_drive",
                              "right_front_drive", "right_rear_drive"), 1)
}
SIGNALS.update({EFF | (0x02051940 + i): (i, name, "absolute_revolutions")
                for i, name in ((5, "left_front_steer"), (6, "right_front_steer"))})
CAN_FRAME = struct.Struct("=IB3x8s")
STALE_NS = 1_000_000_000  # Diagnostic display threshold only.


class Readings:
    """Six independent last-valid samples, with age measured from kernel reception."""

    def __init__(self):
        self.samples = {}

    def receive(self, data, received_real, now_real, now_mono):
        """Translate queue residence into sample age before starting monotonic aging."""
        if len(data) != CAN_FRAME.size or received_real is None:
            return
        frame_id, length, payload = CAN_FRAME.unpack(data)
        if frame_id not in SIGNALS or length != 8:
            return
        value, = struct.unpack_from("<f", payload)
        if not math.isfinite(value) or received_real > now_real:
            return
        sample_time = now_mono - (now_real - received_real)
        self.samples[frame_id] = (value, sample_time)

    def reading(self, frame_id, now):
        """Return state, raw value and age. Missing has neither a value nor an age."""
        if frame_id not in self.samples:
            return "missing", None, None
        value, stamp = self.samples[frame_id]
        age = now - stamp
        return ("fresh" if 0 <= age < STALE_NS else "stale"), value, age
