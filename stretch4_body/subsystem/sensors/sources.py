"""Reads each physical sensor on its own thread and hands its frames to the `SensorHub`.

A source yields batches of `(channel, monotonic timestamp, data)`. Camera data is an unprocessed
`subsystem.cameras` `ImageFrame`: a JPEG bitstream for the cameras the device was opened to compress, and raw
pixels, decoded on the device, for the others. It is not decoded here, so JPEG that nobody asks to see never is.
"""
import json
import logging
import threading
import time
from abc import ABC, abstractmethod
from collections.abc import Callable, Iterator
from dataclasses import dataclass, replace
from typing import Any, NamedTuple

import numpy as np

from stretch4_body.subsystem.sensors.errors import SensorError
from stretch4_body.subsystem.sensors.sync import LidarClock, to_monotonic

logger = logging.getLogger(__name__)

Batch = list[tuple[str, float, Any]]

LIDAR_SWEEP_S = 0.1


@dataclass
class LidarPoints:
    points: np.ndarray
    intensity: np.ndarray


class Jpeg(NamedTuple):
    """How a camera's on-device encoder compresses it. Compares by quality, so `max()` picks the best."""

    is_lossless: bool
    quality: int

    def __str__(self) -> str:
        return "lossless" if self.is_lossless else f"quality {self.quality}"


class SensorSource(ABC):
    """One device, opened with a set of channels. `SensorHub` serializes calls to `open()` and `close()`."""

    description: str
    reopen_wait_s = 0.0
    """How long the device may stay unavailable after it is closed."""

    def __init__(self):
        self.channels: frozenset[str] = frozenset()
        """The channels the device is open with. Empty when it is closed."""
        self.configs: dict[str, str] = {}
        """The camera configurations it was last opened with, by channel. See `hub.resolve_config()`."""
        self.jpeg: dict[str, Jpeg] = {}
        """The channels it captures as JPEG, among `channels`, and how. The other cameras are captured raw."""
        self.error: Exception | None = None
        """Why the source stopped, if it stopped on its own."""
        self.opened_at = 0.0
        self._on_batch: Callable[[Batch], None] = lambda batch: None
        self._closed_at = float("-inf")
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @abstractmethod
    def _open_device(self, channels: frozenset[str], configs: dict[str, str], jpeg: dict[str, Jpeg]) -> frozenset[str]:
        """Opens the device so it delivers at least `channels`, and returns the channels it will deliver.
        `configs` has the configuration of the cameras that need one, by channel. `jpeg` has the cameras to
        capture as JPEG, and how. The rest are captured raw. Both override what `configs` says about JPEG."""

    @abstractmethod
    def _read(self) -> Iterator[Batch | None]:
        """Yields batches of new frames, or None when there was nothing new."""

    @abstractmethod
    def _close_device(self):
        """Releases the device. Must cope with `_open_device()` having failed part way."""

    @property
    def compressed(self) -> frozenset[str]:
        """The channels it captures as JPEG."""
        return frozenset(self.jpeg)

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and self.error is None

    def open(self, channels: frozenset[str], configs: dict[str, str], jpeg: dict[str, Jpeg],
             on_batch: Callable[[Batch], None], is_idle: Callable[[], bool]):
        """Blocks until the device is open. `jpeg` has the cameras to capture as JPEG, and how. `is_idle` is polled
        to let the device close itself once unused."""
        self._stop.clear()
        self.error = None
        self._on_batch = on_batch
        self.configs = dict(configs)
        retry_until = self._closed_at + self.reopen_wait_s
        while True:
            try:
                self.channels = self._open_device(channels, self.configs, dict(jpeg))
                self.jpeg = {channel: settings for channel, settings in jpeg.items() if channel in self.channels}
                break
            except Exception as error:
                self._close_device()
                if time.monotonic() >= retry_until:
                    raise SensorError(f"Could not open the {self.description}: {error}") from error
                time.sleep(1.0)
        self.opened_at = time.monotonic()
        self._thread = threading.Thread(
            target=self._run, args=(on_batch, is_idle), name=f"Sensor {self.description}", daemon=True)
        self._thread.start()

    def close(self):
        if self._thread is None:
            return
        self._stop.set()
        self._thread.join(timeout=2.0)
        if self._thread.is_alive():
            # The driver is blocked waiting for a frame that is not coming. Closing the device unblocks it.
            self._close_device()
            self._thread.join(timeout=5.0)
            if self._thread.is_alive():
                logger.error(f"The {self.description} did not stop. It may keep its device until the Stretch Body "
                             "Server restarts.")
        self._thread = None

    def _run(self, on_batch: Callable[[Batch], None], is_idle: Callable[[], bool]):
        try:
            for batch in self._read():
                if self._stop.is_set():
                    return
                if batch:
                    on_batch(batch)
                if is_idle():
                    logger.info(f"Closing the {self.description}, since no stream uses it anymore.")
                    return
            raise RuntimeError("the stream ended unexpectedly")
        except Exception as error:
            if not self._stop.is_set():
                self.error = error
                logger.error(f"The {self.description} stopped: {error}")
        finally:
            self._close_device()
            self.channels = frozenset()
            self.jpeg = {}
            self._closed_at = time.monotonic()
            on_batch([])  # Wakes anyone waiting, so they notice the source stopped.


class _LuxonisSource(SensorSource):
    """A Luxonis device opened through `RGBPipelineController`, which is what the `stream_*_camera()`
    functions use. They hide the controller, and it is needed here to close the device on request."""

    reopen_wait_s = 15.0  # It drops off the USB bus for a few seconds after it is closed.

    def __init__(self):
        super().__init__()
        self._controller = None

    def _open_controller(self, camera_type, cameras: frozenset[str], configs: dict[str, str],
                         jpeg: dict[str, Jpeg], **kwargs):
        """Opens `camera_type`, the synced camera that delivers `cameras`. Each of them gets a configuration here,
        including the ones with none in `configs`, so that it is captured as JPEG exactly when it is in `jpeg`:
        the on-device encoder is only used for cameras a stream wants compressed."""
        from stretch4_body.subsystem.cameras.controllers.camera_pipeline_controller import RGBPipelineController
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
        from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig

        camera_configs = {}
        for channel in sorted(cameras):
            camera = RGBCameras[channel]
            config = RGBCameraConfig.from_dict(json.loads(configs[channel])) if channel in configs else camera.config
            settings = jpeg.get(channel)
            if settings is None:
                camera_configs[camera] = replace(config, is_compressed=False)
            else:
                camera_configs[camera] = replace(config, is_compressed=True, is_lossless=settings.is_lossless,
                                                 jpeg_quality=settings.quality)

        self._controller = RGBPipelineController(
            camera_type=camera_type, recording_directory=None, show_image_in=None, is_rotate=False,
            is_rectify=False, is_crop=False, ai_models_to_use=[], detect_aruco_marker_size=None,
            camera_configs=camera_configs, **kwargs)

    def _close_device(self):
        controller, self._controller = self._controller, None
        if controller is not None:
            try:
                controller.stop()
            except Exception as error:
                logger.warning(f"Could not close the {self.description} cleanly: {error}")


class HeadCameraSource(_LuxonisSource):
    """The left and right head cameras, plus the center camera only when it was asked for.

    The Luxonis pipeline is fixed once it starts, so adding the center camera means reopening it.
    """

    description = "head cameras"

    def _open_device(self, channels, configs, jpeg):
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        if "head_center" in channels:
            cameras = frozenset({"head_left", "head_right", "head_center"})
            self._open_controller(RGBCameras.synced_left_right_center(), cameras, configs, jpeg)
            return cameras
        cameras = frozenset({"head_left", "head_right"})
        self._open_controller(RGBCameras.synced_left_right(), cameras, configs, jpeg)
        return cameras

    def _read(self):
        for frame in self._controller.get_frame_synced(is_run_pipeline=False):
            batch = [("head_left", frame.left), ("head_right", frame.right), ("head_center", frame.center)]
            yield [(channel, to_monotonic(image.timestamp), image) for channel, image in batch if image is not None]


class GripperCameraSource(_LuxonisSource):
    """The gripper's stereo pair, its depth map, and the IMU in the same camera.

    The IMU is always read, since it costs next to nothing and adding it later would mean reopening the camera.
    """

    description = "gripper camera"

    def _open_device(self, channels, configs, jpeg):
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        # IMU readings skip _read(), so they do not wait for the next image.
        self._open_controller(
            RGBCameras.gripper_rgbd, frozenset({"gripper_left", "gripper_right"}), configs, jpeg,
            on_imu=lambda sample: self._on_batch([("gripper_imu", to_monotonic(sample.timestamp), sample)]))
        images = frozenset({"gripper_left", "gripper_right", "gripper_depth"})
        if self._controller.camera.has_imu:
            return images | {"gripper_imu"}
        if "gripper_imu" in channels:
            raise SensorError("it has no supported IMU.")
        return images

    def _read(self):
        from stretch4_body.subsystem.cameras.models.image_frame import ImageFrame

        for frame in self._controller.get_frame_synced(is_run_pipeline=False):
            right = frame.right
            # Depth is computed from this same stereo pair, so it gets the timestamp of the image it is aligned to.
            depth = ImageFrame(timestamp=right.timestamp, frame_number=right.frame_number, image=frame.depth)
            yield [
                ("gripper_left", to_monotonic(frame.left.timestamp), frame.left),
                ("gripper_right", to_monotonic(right.timestamp), right),
                ("gripper_depth", to_monotonic(right.timestamp), depth),
            ]


class LidarSource(SensorSource):
    """One Hesai lidar. The two are separate devices, so asking for one leaves the other off."""

    def __init__(self, side: str):
        super().__init__()
        self.side = side
        self.description = f"{side} lidar"
        self._stream = None

    def _open_device(self, channels, configs, jpeg):
        from stretch4_pyhesai_wrapper import stream_lidar_left, stream_lidar_right

        self._stream = stream_lidar_left() if self.side == "left" else stream_lidar_right()
        next(self._stream)  # The generator connects to the lidar on its first step.
        return frozenset({f"lidar_{self.side}"})

    def _read(self):
        clock = LidarClock()
        while not self._stop.is_set():
            frame = next(self._stream)
            if frame is None:
                time.sleep(0.005)
                yield None
                continue
            midpoint = clock.sweep_midpoint(
                frame.frame_start_timestamp, frame.frame_start_timestamp + LIDAR_SWEEP_S, frame.timestamp_system)
            yield [(f"lidar_{self.side}", midpoint, LidarPoints(frame.points, frame.intensity))]

    def _close_device(self):
        stream, self._stream = self._stream, None
        if stream is not None:
            stream.close()
