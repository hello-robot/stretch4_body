"""Owns the robot's sensors, and puts together synchronized sets of frames from them.

There is one, inside the Stretch Body Server's sensor process, and every `SensorClient` shares it.
"""
import logging
import os
import threading
import time
from collections import defaultdict, deque
from collections.abc import Iterable, Mapping
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

from stretch4_body.subsystem.sensors.errors import SensorError, SensorTimeoutError
from stretch4_body.subsystem.sensors.joint_states import JointStateHistory
from stretch4_body.subsystem.sensors.payloads import PayloadBuilder
from stretch4_body.subsystem.sensors.sources import (
    Batch,
    GripperCameraSource,
    HeadCameraSource,
    LidarSource,
    RosSource,
    SensorSource,
)
from stretch4_body.subsystem.sensors.streams import ROS_PREFIX, StreamSpec, device_of
from stretch4_body.subsystem.sensors.sync import (
    MAX_SYNC_SKEW_S,
    Sample,
    select_synced,
    system_clock_offset,
)

logger = logging.getLogger(__name__)

FRAME_HISTORY_S = 1.0
IMU_HISTORY_S = 10.0
"""IMU readings are tiny, and clients get all of them since their previous frame, so more are kept."""
IDLE_CLOSE_S = 5.0
"""How long a device stays open after the last stream using it closes."""
MAX_JOINT_SKEW_S = 0.05
"""The Stretch Body Server publishes joint states every 0.01 s."""
FIRST_FRAME_TIMEOUT_S = 30.0
"""A device that was just opened gets at least this long to deliver. The ROS 2 camera nodes advertise
their topics well before the camera has booted."""


@dataclass
class Bundle:
    """A synchronized set with one payload per requested stream."""

    timestamp: float
    """The instant the set is synced to, on the system clock."""
    payloads: dict[str, dict]
    """Keyed by `StreamSpec.key`."""
    timestamps: dict[str, float]
    """When each stream's own data was captured, on the system clock. Keyed by `StreamSpec.key`."""
    joint_states: dict
    robot_id: str | None
    cursor: dict[str, float]
    """The frame used from each channel. Pass it back as `after` to only get newer ones."""


def _default_sources() -> dict[str, SensorSource]:
    return {
        "head": HeadCameraSource(),
        "gripper": GripperCameraSource(),
        "lidar_left": LidarSource("left"),
        "lidar_right": LidarSource("right"),
        "ros": RosSource(),
    }


def _source_name(channel: str) -> str:
    return "ros" if channel.startswith(ROS_PREFIX) else device_of(channel)


class SensorHub:
    def __init__(self, sources: dict[str, SensorSource] | None = None):
        self._sources = sources if sources is not None else _default_sources()
        self._open_lock = threading.Lock()
        """Held while opening or closing devices."""
        self._updated = threading.Condition()
        """Guards the fields below, and is notified whenever a frame or joint state arrives."""
        self._history: dict[str, deque[Sample]] = defaultdict(deque)
        self._last_needed: dict[str, float] = {}
        self._stopped = False

        self._leases: dict[str, tuple[frozenset[str], float]] = {}
        """Deliberately not behind a lock. A stream gives up its lease when it is garbage collected, which
        can happen in any thread at any point, so waiting for a lock there could deadlock."""

        self._joint_states = JointStateHistory(on_update=self._notify)
        self._builder = PayloadBuilder()
        self._workers = ThreadPoolExecutor(max_workers=4, thread_name_prefix="SensorPayload")

    def set_lease(self, owner: str, specs: Iterable[StreamSpec], ttl_s: float = float("inf")):
        """Tells the hub every stream `owner` wants, whether or not it is reading them right now.

        This is how the head cameras are opened once with everything that is going to be read from them,
        and how devices get closed. An empty `specs` or an expired lease releases the owner's devices.
        """
        channels = frozenset(channel for spec in specs for channel in spec.channels)
        if channels:
            self._leases[owner] = (channels, time.monotonic() + ttl_s)
        else:
            self._leases.pop(owner, None)

    def next_bundle(self, specs: list[StreamSpec], after: Mapping[str, float], timeout_s: float) -> Bundle:
        """Blocks until every stream in `specs` has a frame newer than `after`, and returns them matched.

        Raises `SensorTimeoutError` if that takes longer than `timeout_s`, not counting the time it takes
        to open devices.
        """
        channels = frozenset(channel for spec in specs for channel in spec.channels)
        # Monotonic time restarts at boot, so a remote client's cursor can outlive it.
        after = {channel: timestamp for channel, timestamp in after.items() if timestamp <= time.monotonic()}

        while True:
            self._open_sources(channels)
            selection = self._wait_for_selection(channels, after, timeout_s)
            if selection is not None:
                break
        instant, samples, joint_states = selection
        histories = self._histories_since(channels, after, samples)

        offset = system_clock_offset()
        # Built in parallel. Clouds go first, since streams using the same lidars share one and wait for it.
        clouds = {lidars: self._workers.submit(self._builder.merge_clouds, lidars, spec, samples)
                  for lidars, spec in {spec.lidars: spec for spec in specs if spec.lidars}.items()}
        payloads = {spec.key: self._workers.submit(self._builder.build, spec, samples, offset, clouds, histories)
                    for spec in specs}

        return Bundle(
            timestamp=instant + offset,
            payloads={key: payload.result() for key, payload in payloads.items()},
            timestamps={
                spec.key: sum(samples[channel].timestamp for channel in _primary_channels(spec))
                / len(_primary_channels(spec)) + offset
                for spec in specs
            },
            joint_states={**joint_states.data, "timestamp": joint_states.timestamp + offset},
            robot_id=os.environ.get("HELLO_FLEET_ID"),
            cursor={channel: sample.timestamp for channel, sample in samples.items()},
        )

    def rest(self):
        """Stops recording joint states once no sensor is open. The next request starts it again."""
        if self._open_lock.acquire(blocking=False):
            try:
                if not any(source.running for source in self._sources.values()):
                    self._joint_states.stop()
            finally:
                self._open_lock.release()

    def stop(self):
        with self._updated:
            self._stopped = True
            self._updated.notify_all()
        with self._open_lock:
            for source in self._sources.values():
                source.close()
        self._joint_states.stop()
        self._workers.shutdown(wait=False)

    # ---------------------------------------------------------------- devices

    def _open_sources(self, channels: frozenset[str]):
        by_source = defaultdict(set)
        for channel in channels:
            by_source[_source_name(channel)].add(channel)

        with self._open_lock:
            if self._stopped:
                raise SensorError("The sensors were stopped.")
            self._joint_states.start()
            for name, needed in by_source.items():
                source = self._sources[name]
                if source.running and needed <= source.channels:
                    continue
                self._check_not_open_both_ways(needed)
                # Open with everything that is wanted, not just what is being read at this moment.
                wanted = frozenset(needed | {c for c in self._wanted_channels() if _source_name(c) == name})
                if source.running and source.extend(wanted):
                    continue
                if source.running:
                    logger.info(f"Reopening the {source.description} to add {', '.join(sorted(needed - source.channels))}.")
                source.close()
                with self._updated:
                    self._last_needed[name] = time.monotonic()
                source.open(wanted, self._on_batch, lambda name=name: self._is_idle(name))

    def _wanted_channels(self) -> set[str]:
        now = time.monotonic()
        return {channel for channels, expiry in list(self._leases.values()) if expiry > now for channel in channels}

    def _check_not_open_both_ways(self, needed: set[str]):
        """A device cannot be read directly while a ROS 2 node has it, or the other way around."""
        for channel in needed:
            over_ros = channel.startswith(ROS_PREFIX)
            other = self._sources[device_of(channel) if over_ros else "ros"]
            if not other.running or all(device_of(c) != device_of(channel) for c in other.channels):
                continue
            if any(device_of(c) == device_of(channel) and c.startswith(ROS_PREFIX) != over_ros
                   for c in self._wanted_channels()):
                raise SensorError(
                    f"The {device_of(channel).replace('_', ' ')} sensor is already being streamed with "
                    f"use_ros={not over_ros}. Use the same use_ros for every stream of one device.")
            other.close()  # It is only still open because it was used moments ago.

    def _is_idle(self, name: str) -> bool:
        """Whether a source has gone unused for long enough to close."""
        wanted = any(_source_name(channel) == name for channel in self._wanted_channels())
        with self._updated:
            now = time.monotonic()
            if wanted:
                self._last_needed[name] = now
            return now - self._last_needed.get(name, now) > IDLE_CLOSE_S

    # ----------------------------------------------------------------- frames

    def _notify(self):
        with self._updated:
            self._updated.notify_all()

    def _on_batch(self, batch: Batch):
        with self._updated:
            for channel, timestamp, data in batch:
                history = self._history[channel]
                if history and timestamp <= history[-1].timestamp:
                    continue
                history.append(Sample(timestamp, data))
                keep_s = IMU_HISTORY_S if channel.endswith("_imu") else FRAME_HISTORY_S
                while timestamp - history[0].timestamp > keep_s:
                    history.popleft()
            self._updated.notify_all()

    def _histories_since(self, channels, after, samples) -> dict[str, list[Sample]]:
        """Every IMU reading after the last one used, up to and including the chosen one. Just the chosen one if
        none was used before, since a new stream should not start with readings from before it was opened."""
        with self._updated:
            return {
                channel: [sample for sample in self._history[channel]
                          if after.get(channel, samples[channel].timestamp) < sample.timestamp < samples[channel].timestamp]
                + [samples[channel]]
                for channel in channels if channel.endswith("_imu")
            }

    def _wait_for_selection(self, channels, after, timeout_s) -> tuple[float, dict[str, Sample], Sample] | None:
        """The next synced samples and their joint states. None if a device closed, so it has to be reopened."""
        sources = [self._sources[name] for name in {_source_name(channel) for channel in channels}]
        started = time.monotonic()
        with self._updated:
            while True:
                if self._stopped:
                    raise SensorError("The sensors were stopped.")
                for source in sources:
                    if source.error is not None:
                        raise SensorError(f"The {source.description} stopped: {source.error}") from source.error
                    if not source.running:
                        return None

                selected = select_synced({channel: self._history[channel] for channel in channels}, after)
                if selected is not None:
                    instant, samples = selected
                    joint_states = self._joint_states.nearest(instant, MAX_JOINT_SKEW_S)
                    if joint_states is not None:
                        return instant, samples, joint_states

                now = time.monotonic()
                deadline = started + timeout_s
                for source in sources:
                    deadline = max(deadline, source.opened_at + timeout_s)
                    if not all(self._history[c] and self._history[c][-1].timestamp > source.opened_at
                               for c in channels if self._sources[_source_name(c)] is source):
                        deadline = max(deadline, source.opened_at + FIRST_FRAME_TIMEOUT_S)
                if now >= deadline:
                    raise SensorTimeoutError(self._explain_timeout(channels, after))
                self._updated.wait(timeout=min(deadline - now, 0.5))

    def _explain_timeout(self, channels, after) -> str:
        if not self._joint_states.has_recent():
            return ("No joint states are arriving from the Stretch Body Server. Check that it is running with "
                    "`stretch_body_server --status`.")
        now = time.monotonic()
        silent = [channel for channel in sorted(channels)
                  if not self._history[channel] or self._history[channel][-1].timestamp <= after.get(channel, 0.0)]
        if silent:
            return f"No new frames from {', '.join(silent)}."
        ages = ", ".join(f"{channel} {now - self._history[channel][-1].timestamp:.2f} s"
                         for channel in sorted(channels))
        return (f"No frames were captured within {MAX_SYNC_SKEW_S} s of each other. "
                f"Age of the newest frame of each: {ages}.")


def _primary_channels(spec: StreamSpec) -> tuple[str, ...]:
    """The channels that decide when a stream's data was captured. For RGB-D that is the image."""
    return spec.channels[:1] if spec.name.startswith("rgbd_") else spec.channels
