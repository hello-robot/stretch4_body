"""Reads each physical sensor on its own thread and hands its frames to the `SensorHub`.

A source yields batches of `(channel, monotonic timestamp, data)`. Camera data is an unprocessed
`subsystem.cameras` `ImageFrame`, still JPEG compressed, so frames nobody asks for are never decoded.
"""
import json
import logging
import threading
import time
from abc import ABC, abstractmethod
from collections import defaultdict
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from typing import Any

import numpy as np

from stretch4_body.subsystem.sensors.errors import SensorError
from stretch4_body.subsystem.sensors.streams import ROS_PREFIX
from stretch4_body.subsystem.sensors.sync import LidarClock, to_monotonic

logger = logging.getLogger(__name__)

Batch = list[tuple[str, float, Any]]

LIDAR_SWEEP_S = 0.1


@dataclass
class LidarPoints:
    points: np.ndarray
    intensity: np.ndarray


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
        self.error: Exception | None = None
        """Why the source stopped, if it stopped on its own."""
        self.opened_at = 0.0
        self._on_batch: Callable[[Batch], None] = lambda batch: None
        self._closed_at = float("-inf")
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @abstractmethod
    def _open_device(self, channels: frozenset[str], configs: dict[str, str]) -> frozenset[str]:
        """Opens the device so it delivers at least `channels`, and returns the channels it will deliver.
        `configs` has the configuration of the cameras that need one, by channel."""

    @abstractmethod
    def _read(self) -> Iterator[Batch | None]:
        """Yields batches of new frames, or None when there was nothing new."""

    @abstractmethod
    def _close_device(self):
        """Releases the device. Must cope with `_open_device()` having failed part way."""

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and self.error is None

    def extend(self, channels: frozenset[str]) -> bool:
        """Adds channels while open, if the device can. Returns False if it has to be reopened instead."""
        return False

    def open(self, channels: frozenset[str], configs: dict[str, str], on_batch: Callable[[Batch], None],
             is_idle: Callable[[], bool]):
        """Blocks until the device is open. `is_idle` is polled to let the device close itself once unused."""
        self._stop.clear()
        self.error = None
        self._on_batch = on_batch
        self.configs = dict(configs)
        retry_until = self._closed_at + self.reopen_wait_s
        while True:
            try:
                self.channels = self._open_device(channels, self.configs)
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
            self._closed_at = time.monotonic()
            on_batch([])  # Wakes anyone waiting, so they notice the source stopped.


class _LuxonisSource(SensorSource):
    """A Luxonis device opened through `RGBPipelineController`, which is what the `stream_*_camera()`
    functions use. They hide the controller, and it is needed here to close the device on request."""

    reopen_wait_s = 15.0  # It drops off the USB bus for a few seconds after it is closed.

    def __init__(self):
        super().__init__()
        self._controller = None

    def _open_controller(self, camera_type, configs: dict[str, str], **kwargs):
        from stretch4_body.subsystem.cameras.controllers.camera_pipeline_controller import RGBPipelineController
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
        from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig

        self._controller = RGBPipelineController(
            camera_type=camera_type, recording_directory=None, show_image_in=None, is_rotate=False,
            is_rectify=False, is_crop=False, ai_models_to_use=[], detect_aruco_marker_size=None,
            camera_configs={RGBCameras[channel]: RGBCameraConfig.from_dict(json.loads(config))
                            for channel, config in configs.items()},
            **kwargs)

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

    def _open_device(self, channels, configs):
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        if "head_center" in channels:
            self._open_controller(RGBCameras.synced_left_right_center().compressed, configs)
            return frozenset({"head_left", "head_right", "head_center"})
        self._open_controller(RGBCameras.synced_left_right().compressed, configs)
        return frozenset({"head_left", "head_right"})

    def _read(self):
        for frame in self._controller.get_frame_synced(is_run_pipeline=False):
            batch = [("head_left", frame.left), ("head_right", frame.right), ("head_center", frame.center)]
            yield [(channel, to_monotonic(image.timestamp), image) for channel, image in batch if image is not None]


class GripperCameraSource(_LuxonisSource):
    """The gripper's stereo pair, its depth map, and the IMU in the same camera.

    The IMU is always read, since it costs next to nothing and adding it later would mean reopening the camera.
    """

    description = "gripper camera"

    def _open_device(self, channels, configs):
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        # IMU readings skip _read(), so they do not wait for the next image.
        self._open_controller(RGBCameras.gripper_rgbd.compressed, configs, on_imu=lambda sample: self._on_batch(
            [("gripper_imu", to_monotonic(sample.timestamp), sample)]))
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

    def _open_device(self, channels, configs):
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


class RosSource(SensorSource):
    """Every sensor, read from the ROS 2 topics of the nodes in `stretch_core`.

    `stretch_python_bridge` checks whether each topic is running and launches its node if not. Nodes it
    launched are stopped again when this source closes. Nodes that were already running are left alone.
    """

    description = "ROS 2 sensor topics"

    def __init__(self):
        super().__init__()
        self._manager = None
        self._channel_of: dict[str, str] = {}

    def _open_device(self, channels, configs):
        try:
            import stretch_python_bridge as bridge
        except ImportError as error:
            raise SensorError("the Stretch Body Server was started without the stretch4_ros2 workspace. Build it with "
                              "`colcon build`, run `source ~/ament_ws/install/setup.bash`, and then run "
                              f"`stretch_body_server --restart` in the same terminal ({error}).") from error

        streams = {
            "head_left": bridge.stream_camera_left_compressed,
            "head_right": bridge.stream_camera_right_compressed,
            "head_center": bridge.stream_camera_center_compressed,
            "gripper_left": bridge.stream_gripper_left_compressed,
            "gripper_right": bridge.stream_gripper_right_compressed,
            "gripper_depth": bridge.stream_gripper_stereo_compressed,
            "gripper_imu": bridge.stream_gripper_imu,
            "lidar_left": bridge.stream_lidar_points_left,
            "lidar_right": bridge.stream_lidar_points_right,
        }
        if self._manager is None:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            if not rclpy.ok():
                # Otherwise it shuts ROS down on SIGTERM, before this process gets to close its sensors.
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            self._manager = bridge.StreamManager()
            self._channel_of = {}
        channel_of = dict(self._channel_of)
        for channel in sorted(channels - set(channel_of.values())):
            stream = streams[channel.removeprefix(ROS_PREFIX)](stream_manager=self._manager)
            channel_of[self._manager.generator_to_topic[stream]] = channel
        self._manager.ensure_topics_running()
        self._channel_of = channel_of  # Replaced rather than updated, since _read() may be iterating over it.
        return frozenset(channel_of.values())

    def extend(self, channels):
        self.channels = self._open_device(channels, {})
        return True

    def _read(self):
        clocks = defaultdict(LidarClock)
        for message in self._manager.messages(timeout=0.2):
            self._manager.check_launched_nodes()
            topic, frame = message or (None, None)
            channel = self._channel_of.get(topic)
            if channel is None:
                yield None
            elif channel.startswith(f"{ROS_PREFIX}lidar_"):
                midpoint = clocks[channel].sweep_midpoint(
                    frame.timestamp, frame.timestamp + LIDAR_SWEEP_S, time.time())
                yield [(channel, midpoint, LidarPoints(frame.points, np.ravel(frame.intensity)))]
            else:
                yield [(channel, to_monotonic(frame.timestamp), frame)]

    def _close_device(self):
        manager, self._manager = self._manager, None
        if manager is not None:
            manager.close()
