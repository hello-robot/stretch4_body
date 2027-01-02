"""Owns the robot's sensors, and puts together synchronized sets of frames from them.

There is one, inside the Stretch Body Server's sensor process, and every `SensorClient` shares it.
"""
import functools
import json
import logging
import os
import threading
import time
from collections import defaultdict, deque
from collections.abc import Iterable, Mapping
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace

from stretch4_body.subsystem.sensors.errors import SensorError, SensorTimeoutError
from stretch4_body.subsystem.sensors.joint_states import JointStateHistory
from stretch4_body.subsystem.sensors.payloads import PayloadBuilder
from stretch4_body.subsystem.sensors.sources import (
    Batch,
    GripperCameraSource,
    HeadCameraSource,
    Jpeg,
    LidarSource,
    SensorSource,
)
from stretch4_body.subsystem.sensors.streams import StreamSpec, device_of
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
IDLE_CLOSE_S = 60.0
"""How long a device stays open after the last stream using it closes, unless the hub is given another value.
The Stretch Body Server uses `robot.server.sensor_idle_close_s` from the robot parameters."""
MAX_JOINT_SKEW_S = 0.05
"""The Stretch Body Server publishes joint states every 0.01 s."""
FIRST_FRAME_TIMEOUT_S = 30.0
"""A device that was just opened gets at least this long to deliver. A camera can take a while to boot."""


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


@dataclass(frozen=True)
class _Lease:
    channels: frozenset[str]
    configs: frozenset[tuple[str, str]]
    """(channel, configuration) for every camera the owner streams, resolved by `resolve_config()`."""
    jpeg: dict[str, Jpeg]
    """The cameras the owner wants captured as JPEG, and how. See `_jpeg_of()`."""
    expiry: float


PER_STREAM_FIELDS = ("rotate_number_of_times", "distortion_model", "sensor_pixel_size_mm")
"""`RGBCameraConfig` fields that only matter to the stream asking, since they are applied on the computer and not
by the camera. Streams of one camera may differ on them. Each stream's own come with its images, as `rotate_k`."""
JPEG_FIELDS = ("is_compressed", "is_lossless", "jpeg_quality")
"""`RGBCameraConfig` fields that the hub works out from every stream of a camera. See `_jpeg_of()`."""


@functools.lru_cache(maxsize=64)
def _parse_config(channel: str, config: str | None):
    """A `StreamSpec` configuration as an `RGBCameraConfig` for `channel`, or the one in `CAMERA_CONFIGS` for None."""
    from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
    from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig

    camera = RGBCameras[channel]
    try:
        return camera.config_or(None if config is None else RGBCameraConfig.from_dict(json.loads(config)))
    except (KeyError, TypeError, ValueError) as error:
        raise SensorError(f"Invalid camera configuration for {channel}: {error!r}") from error


@functools.lru_cache(maxsize=64)
def resolve_config(channel: str, config: str | None) -> str:
    """The configuration a camera is opened with, as canonical JSON, so that two streams asking for the same one
    compare equal. `config` is a `StreamSpec` configuration, or None for the one in `CAMERA_CONFIGS`.

    Only what the camera itself does is compared. So `PER_STREAM_FIELDS` and `JPEG_FIELDS` are reset to the
    defaults here, and two streams that differ only in those share the camera without an error."""
    from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

    default = RGBCameras[channel].config
    resolved = replace(_parse_config(channel, config),
                       **{name: getattr(default, name) for name in PER_STREAM_FIELDS + JPEG_FIELDS})
    return json.dumps(resolved.to_dict(), sort_keys=True)


def _jpeg_of(specs: Iterable[StreamSpec]) -> dict[str, Jpeg]:
    """The cameras that some stream in `specs` wants captured as JPEG, and how. Where those streams ask for different
    JPEG settings, the best quality wins. Streams that did not ask for JPEG have no say, since their configuration's
    JPEG settings only apply to JPEG they asked for."""
    jpeg: dict[str, Jpeg] = {}
    for spec in specs:
        for channel in spec.compressed_channels:
            config = _parse_config(channel, spec.config_of(channel))
            settings = Jpeg(bool(config.is_lossless), int(config.jpeg_quality))
            jpeg[channel] = max(jpeg.get(channel, settings), settings)
    return jpeg


def _merge_jpeg(*jpegs: dict[str, Jpeg]) -> dict[str, Jpeg]:
    """The best settings for each camera in any of `jpegs`."""
    merged: dict[str, Jpeg] = {}
    for jpeg in jpegs:
        for channel, settings in jpeg.items():
            merged[channel] = max(merged.get(channel, settings), settings)
    return merged


def _differences(config: str, other: str) -> str:
    config, other = json.loads(config), json.loads(other)
    return ", ".join(f"{name} {config[name]!r} instead of {other[name]!r}"
                     for name in sorted(config) if config[name] != other.get(name))


def _default_sources() -> dict[str, SensorSource]:
    return {
        "head": HeadCameraSource(),
        "gripper": GripperCameraSource(),
        "lidar_left": LidarSource("left"),
        "lidar_right": LidarSource("right"),
    }


class SensorHub:
    def __init__(self, sources: dict[str, SensorSource] | None = None, idle_close_s: float = IDLE_CLOSE_S):
        """`idle_close_s` is how long a device stays open after the last stream using it closes."""
        self._sources = sources if sources is not None else _default_sources()
        self._idle_close_s = idle_close_s
        self._open_lock = threading.Lock()
        """Held while opening or closing devices."""
        self._updated = threading.Condition()
        """Guards the fields below, and is notified whenever a frame or joint state arrives."""
        self._history: dict[str, deque[Sample]] = defaultdict(deque)
        self._last_needed: dict[str, float] = {}
        self._stopped = False

        self._leases: dict[str, _Lease] = {}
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
        specs = list(specs)
        channels = frozenset(channel for spec in specs for channel in spec.channels)
        if channels:
            try:
                configs, jpeg = self._configs_of(specs), _jpeg_of(specs)
            except SensorError:
                configs, jpeg = {}, {}  # next_bundle() reports it.
            self._leases[owner] = _Lease(channels, frozenset(configs.items()), jpeg, time.monotonic() + ttl_s)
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
            self._open_sources(specs)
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

    def device_status(self) -> dict[str, dict]:
        """Each device's state, by name, for the Stretch Body Server's status.

        `open`: Whether it is open. `channels`: What it delivers while open. `in_use`: Whether a stream wants it.
        `closes_in_s`: For a device that is open and no longer wanted, how long it stays open. `jpeg`: For a
        device that is open, the cameras it captures as JPEG and how, if any. `error`: Why it stopped, if it
        stopped on its own.
        """
        wanted = {device_of(channel) for channel in self._wanted_channels()}
        now = time.monotonic()
        devices = {}
        for name, source in self._sources.items():
            device = {"open": source.running, "channels": ", ".join(sorted(source.channels)), "in_use": name in wanted}
            if source.running and source.jpeg:
                device["jpeg"] = ", ".join(f"{channel} ({settings})" for channel, settings in sorted(source.jpeg.items()))
            if source.running and name not in wanted:
                with self._updated:
                    idle_s = now - self._last_needed.get(name, now)
                device["closes_in_s"] = round(max(self._idle_close_s - idle_s, 0.0), 1)
            if source.error is not None:
                device["error"] = str(source.error)
            devices[name] = device
        return devices

    def release(self) -> tuple[list[str], list[str]]:
        """Closes every open device that no stream wants, without waiting `idle_close_s`, e.g. so that a program can
        open one directly. A device that a stream wants stays open, since that stream would only open it again.

        Returns the names of the devices it closed, and of the open ones it left open because they are wanted.
        """
        released, in_use = [], []
        with self._open_lock:
            wanted = {device_of(channel) for channel in self._wanted_channels()}
            for name, source in self._sources.items():
                if not source.running:
                    continue
                if name in wanted:
                    in_use.append(name)
                    continue
                logger.info(f"Closing the {source.description}, since it was asked to release the sensors.")
                source.close()
                released.append(name)
            if not any(source.running for source in self._sources.values()):
                self._joint_states.stop()
        return released, in_use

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

    def _open_sources(self, specs: list[StreamSpec]):
        by_source = defaultdict(set)
        for spec in specs:
            for channel in spec.channels:
                by_source[device_of(channel)].add(channel)
        requested = self._configs_of(specs)

        with self._open_lock:
            if self._stopped:
                raise SensorError("The sensors were stopped.")
            self._joint_states.start()
            wanted_configs = self._wanted_configs()
            # JPEG wins: a camera is compressed on the device while any stream wants it that way, and the streams that
            # did not ask for JPEG get it decoded. Only when none does is it captured raw.
            wanted_jpeg = _merge_jpeg(_jpeg_of(specs), self._wanted_jpeg())
            for name, needed in by_source.items():
                source = self._sources[name]
                configs = {channel: config for channel, config in requested.items() if device_of(channel) == name}
                jpeg = {channel: settings for channel, settings in wanted_jpeg.items() if device_of(channel) == name}
                reconfigured = self._check_configs(source, configs, wanted_configs)
                recompressed = (frozenset(channel for channel in source.channels if source.jpeg.get(channel) != jpeg.get(channel))
                                if source.running else frozenset())
                if source.running and needed <= source.channels and not reconfigured and not recompressed:
                    continue
                # Open with everything that is wanted, not just what is being read at this moment.
                wanted = frozenset(needed | {c for c in self._wanted_channels() if device_of(c) == name})
                if reconfigured:
                    logger.info(f"Reopening the {source.description} with a new configuration for {', '.join(sorted(reconfigured))}.")
                elif recompressed:
                    logger.info(f"Reopening the {source.description} to capture {_describe_jpeg(recompressed, jpeg)}.")
                elif source.running:
                    logger.info(f"Reopening the {source.description} to add {', '.join(sorted(needed - source.channels))}.")
                opened_with = source.channels
                # Between raw and JPEG, rather than just another quality.
                flipped = recompressed & (source.compressed ^ frozenset(jpeg))
                source.close()
                with self._updated:
                    self._last_needed[name] = time.monotonic()
                    if reconfigured:
                        for channel in opened_with:
                            self._history.pop(channel, None)  # Frames in the old configuration.
                    for channel in flipped:
                        self._history.pop(channel, None)  # So a compressed stream does not get a raw frame, or the other way round.
                # Cameras that others still use keep their configuration, and the rest get the one they are wanted with.
                kept = {channel: config for channel, config in source.configs.items() if (channel, config) in wanted_configs}
                from_leases = {channel: config for channel, config in sorted(wanted_configs) if channel in wanted}
                source.open(wanted, {**from_leases, **kept, **configs}, jpeg, self._on_batch,
                            lambda name=name: self._is_idle(name))

    @staticmethod
    def _configs_of(specs: list[StreamSpec]) -> dict[str, str]:
        """The configuration of every camera in `specs` that needs one, resolved. Raises if they ask for different
        ones. A camera that no stream pins (see `StreamSpec.pinned_camera_channels`) is left out, so it is used
        with whatever configuration it is open with."""
        configs: dict[str, str] = {}
        for spec in specs:
            for channel in spec.pinned_camera_channels:
                config = resolve_config(channel, spec.config_of(channel))
                if configs.setdefault(channel, config) != config:
                    raise SensorError(f"Two streams ask for {channel} with different configurations: "
                                      f"{_differences(config, configs[channel])}. Every stream of a camera must "
                                      "use the same one.")
        return configs

    def _check_configs(self, source: SensorSource, configs: dict[str, str], wanted_configs: set[tuple[str, str]]) -> set[str]:
        """The cameras that have to be reopened to get `configs`. Raises if another stream still uses one of them."""
        reconfigured = set()
        for channel, config in configs.items():
            if not source.running or channel not in source.channels:
                continue
            current = source.configs.get(channel) or resolve_config(channel, None)
            if current == config:
                continue
            if (channel, current) in wanted_configs:
                raise SensorError(
                    f"{channel} is already being streamed with another configuration, so it cannot be opened with "
                    f"{_differences(config, current)}. Every stream of a camera must use the same configuration, "
                    "also across programs.")
            reconfigured.add(channel)
        return reconfigured

    def _live_leases(self) -> list[_Lease]:
        now = time.monotonic()
        return [lease for lease in list(self._leases.values()) if lease.expiry > now]

    def _wanted_channels(self) -> set[str]:
        return {channel for lease in self._live_leases() for channel in lease.channels}

    def _wanted_configs(self) -> set[tuple[str, str]]:
        return {pair for lease in self._live_leases() for pair in lease.configs}

    def _wanted_jpeg(self) -> dict[str, Jpeg]:
        return _merge_jpeg(*(lease.jpeg for lease in self._live_leases()))

    def _is_idle(self, name: str) -> bool:
        """Whether a source has gone unused for long enough to close."""
        wanted = any(device_of(channel) == name for channel in self._wanted_channels())
        with self._updated:
            now = time.monotonic()
            if wanted:
                self._last_needed[name] = now
            return now - self._last_needed.get(name, now) > self._idle_close_s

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
        sources = [self._sources[name] for name in {device_of(channel) for channel in channels}]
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
                               for c in channels if self._sources[device_of(c)] is source):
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


def _describe_jpeg(changed: frozenset[str], jpeg: dict[str, Jpeg]) -> str:
    """What a reopen changes about compression, for the log."""
    parts = [f"{channel} as JPEG ({jpeg[channel]})" if channel in jpeg
             else f"{channel} raw, since no stream wants it as JPEG anymore" for channel in sorted(changed)]
    return " and ".join(parts)


def _primary_channels(spec: StreamSpec) -> tuple[str, ...]:
    """The channels that decide when a stream's data was captured. For RGB-D that is the image."""
    return spec.channels[:1] if spec.stream.is_rgbd else spec.channels
