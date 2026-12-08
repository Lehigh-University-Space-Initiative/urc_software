"""Golden CAN frames and deterministic missing/fresh/stale checks for the observer."""

import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from can_feedback_core import Readings, STALE_NS


def frame(key, payload, length=8):
    return struct.pack("=IB3x", key, length) + bytes.fromhex(payload) + bytes(4)


@pytest.mark.parametrize("key", [0x82051841, 0x82051842, 0x82051843, 0x82051844,
                                 0x82051945, 0x82051946])
def test_independent_signals(key):
    readings = Readings()
    assert readings.reading(key, 0) == ("missing", None, None)
    readings.receive(frame(key, "00000000"), 300, 400, 500)
    assert readings.reading(key, 500) == ("fresh", 0.0, 100)
    assert readings.reading(key, 400 + STALE_NS) == ("stale", 0.0, STALE_NS)


def test_delayed_frame_and_recovery():
    readings = Readings()
    readings.receive(frame(0x82051841, "0000c0bf"), 100, 100 + STALE_NS, 50)
    assert readings.reading(0x82051841, 50) == ("stale", -1.5, STALE_NS)
    readings.receive(frame(0x82051945, "0000803e"), 1000, 1000, 60)
    assert readings.reading(0x82051945, 60) == ("fresh", 0.25, 0)
    assert readings.reading(0x82051841, 60)[0] == "stale"
    readings.receive(frame(0x82051841, "00000000"), 1010, 1010, 70)
    assert readings.reading(0x82051841, 70) == ("fresh", 0.0, 0)


@pytest.mark.parametrize("invalid", [
    frame(0x82051945, "00000000", 2), frame(0x82051945, "0000c07f"),
    frame(0x82051945, "0000807f"), frame(0xC2051945, "00000000"),
    frame(0xA2051945, "00000000"), frame(0x145, "00000000"),
    frame(0x82051845, "00000000"), frame(0x82051941, "00000000"),
    frame(0x82051873, "00000000"), bytes(15)])
def test_invalid_does_not_renew(invalid):
    readings = Readings()
    readings.receive(frame(0x82051945, "0000803e"), 10, 10, 0)
    readings.receive(invalid, 20, 20, STALE_NS)
    assert readings.reading(0x82051945, STALE_NS) == ("stale", 0.25, STALE_NS)
    assert len(readings.samples) == 1

@pytest.mark.parametrize("jump", [-500_000_000, 500_000_000])
def test_receive_clock_step_discards_ambiguous_interval(monkeypatch, jump):
    from types import SimpleNamespace
    import can_feedback

    observer = SimpleNamespace(clock_offset=None)
    mono = iter([100, 101, 200, 201])
    wall = iter([10**10 + 100, 10**10 + 200 + jump])
    monkeypatch.setattr(can_feedback.time, "monotonic_ns", lambda: next(mono))
    monkeypatch.setattr(can_feedback.time, "time_ns", lambda: next(wall))
    can_feedback.Observer.sample_clocks(observer)
    with pytest.raises(OSError, match="timestamp clock changed"):
        can_feedback.Observer.sample_clocks(observer)


def test_preemption_widens_clock_sample_without_invalidating_readings(monkeypatch):
    from types import SimpleNamespace
    import can_feedback

    observer = SimpleNamespace(clock_offset=None)
    mono = iter([100, 101, 200, 10_000_201])
    real = iter([1_100, 10_001_200])
    monkeypatch.setattr(can_feedback.time, "monotonic_ns", lambda: next(mono))
    monkeypatch.setattr(can_feedback.time, "time_ns", lambda: next(real))
    can_feedback.Observer.sample_clocks(observer)
    assert can_feedback.Observer.sample_clocks(observer) == (10_001_200, 200)
