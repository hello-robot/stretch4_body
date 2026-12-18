"""Picks frames from several sensors that were captured at the same time.

Everything here works in `time.monotonic()` seconds, which an NTP correction cannot step.
"""
import time
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

MAX_SYNC_SKEW_S = 0.1
"""Frames further apart than this are never returned as a set. Nearest-frame matching stays within half
the slowest sensor's period, which is 0.05 s for the 10 Hz lidars and center camera."""


@dataclass
class Sample:
    timestamp: float
    data: Any


def system_clock_offset() -> float:
    """Add this to a monotonic timestamp to get the system clock (`time.time()`)."""
    return time.time() - time.monotonic()


def to_monotonic(timestamp: float) -> float:
    """A camera timestamp as monotonic time.

    The Luxonis driver stamps frames with the monotonic clock. The ROS 2 camera node normally shifts
    them to the system clock, but `use_system_timestamp:=false` leaves them as they are. The two clocks
    are decades apart, so the closer one is the one that was used.
    """
    now_monotonic, now_system = time.monotonic(), time.time()
    if abs(timestamp - now_monotonic) < abs(timestamp - now_system):
        return timestamp
    return timestamp - (now_system - now_monotonic)


class LidarClock:
    """Converts a lidar's timestamps to monotonic time, whether or not the lidar is PTP-synced.

    A synced lidar shares the robot's system clock, so its frames appear to arrive a few milliseconds
    after the sweep ends. Anything else means the lidar's clock is free-running. Then the frame that
    appears to arrive soonest had the least delay, and its arrival is taken as the end of its sweep.
    """

    SYNCED_LATENCY_S = (-0.02, 0.25)

    def __init__(self):
        self._latencies = deque(maxlen=50)

    def sweep_midpoint(self, start: float, end: float, arrival: float) -> float:
        """`start` and `end` are on the lidar's clock, and `arrival` on the system clock."""
        self._latencies.append(arrival - end)
        best = min(self._latencies)
        low, high = self.SYNCED_LATENCY_S
        shift = 0.0 if low <= best <= high else best
        return (start + end) / 2.0 + shift - system_clock_offset()


def select_synced(
    history: Mapping[str, Sequence[Sample]],
    after: Mapping[str, float],
    max_skew_s: float = MAX_SYNC_SKEW_S,
) -> tuple[float, dict[str, Sample]] | None:
    """The newest set of matching frames, one per channel, or None if there is no new set yet.

    The set is built around the channel whose newest frame is oldest. Every other channel already has a
    frame from after that instant, so its nearest frame is known and no later arrival can beat it.

    `history` holds each channel's recent frames, oldest first. `after` is the timestamp last used from
    each channel. Only newer frames count, so a frame is never repeated and the set rate is that of the
    slowest channel.

    Returns the instant the set is synced to, and the chosen sample of each channel.
    """
    fresh = {
        channel: [sample for sample in samples if sample.timestamp > after.get(channel, float("-inf"))]
        for channel, samples in history.items()
    }
    if not fresh or not all(fresh.values()):
        return None

    instant = min(samples[-1].timestamp for samples in fresh.values())
    chosen = {
        channel: min(samples, key=lambda sample: abs(sample.timestamp - instant))
        for channel, samples in fresh.items()
    }
    if any(abs(sample.timestamp - instant) > max_skew_s for sample in chosen.values()):
        return None
    return instant, chosen
