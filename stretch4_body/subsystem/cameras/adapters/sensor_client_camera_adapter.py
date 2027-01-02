"""
Adapters that get frames from the Stretch Body Server's sensor process instead of opening a camera.

Only one program can have a camera open. While the server runs, it is the one that opens them, and these let
any number of other programs use the same camera through it.
"""

import logging
import socket
import threading
from collections.abc import Callable, Generator
from concurrent.futures import Future, ThreadPoolExecutor

import numpy as np

from stretch4_body.core import client_server
from stretch4_body.subsystem.cameras.adapters.camera_adapter import CameraAdapter
from stretch4_body.subsystem.cameras.adapters.synced_camera import SyncedCamera
from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
from stretch4_body.subsystem.cameras.models.image_frame import ImageFrame, SyncedImageFrame
from stretch4_body.subsystem.cameras.models.imu_sample import ImuSample
from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig
from stretch4_body.subsystem.sensors.sensor_client import SensorClient, SensorStream
from stretch4_body.subsystem.sensors.streams import SensorStreams
from stretch4_body.subsystem.sensors.sync import system_clock_offset

logger = logging.getLogger(__name__)

SENSOR_STREAMS = {
    RGBCameras.head_left: SensorStreams.camera_left,
    RGBCameras.head_right: SensorStreams.camera_right,
    RGBCameras.head_center: SensorStreams.camera_center,
    RGBCameras.gripper_left: SensorStreams.camera_gripper_left,
    RGBCameras.gripper_right: SensorStreams.camera_gripper_right,
}


def is_sensor_server_running() -> bool:
    """Whether a Stretch Body Server on this computer is serving the sensors. Answers right away."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
        try:
            probe.connect(client_server.PORT_SENSORS)
            return True
        except OSError:
            return False  # No socket file, or one left behind by a server that is gone.


def _to_image_frame(payload: dict, _decoded: dict) -> ImageFrame:
    """The frame as the camera adapters deliver it: stamped with the monotonic clock, not rotated, and maybe compressed."""
    image = payload["image"]
    return ImageFrame(
        timestamp=image["timestamp"] - system_clock_offset(),
        frame_number=image["frame_number"],
        image=np.array(image["pixels"]),
        compression_format="jpeg" if image["is_compressed"] else "",
    )


def _is_compressed(camera_type: RGBCameras, config: RGBCameraConfig | None) -> bool:
    """Whether opening the camera directly would give JPEG: a `*_compressed` camera, or a configuration that says so."""
    return camera_type.config_or(config).is_compressed


def _open_stream(client: SensorClient, camera_type: RGBCameras, sync: bool, config: RGBCameraConfig | None) -> SensorStream[ImageFrame]:
    """Asks for JPEG only for cameras that would give JPEG if opened directly."""
    configs = {camera_type.base: config} if config is not None else None
    return client._stream(SENSOR_STREAMS[camera_type.base], sync=sync, timeout=10.0, configs=configs,
                          decoder=_to_image_frame, is_compressed=_is_compressed(camera_type, config))


def _uncompress_if_needed(frame: ImageFrame, is_compressed: bool) -> ImageFrame:
    """The frame as opening the camera directly gives it. The server sends JPEG while any program wants the camera
    compressed, so frames of a camera that was not asked for compressed may need decoding."""
    if frame.is_compressed() and not is_compressed:
        frame.uncompress()
    return frame


class SensorClientCameraAdapter(CameraAdapter):
    """One camera, read through the Stretch Body Server."""

    def open(self):
        self.client = SensorClient()
        self.camera_type = self.camera_config.camera_type
        self.is_compressed = _is_compressed(self.camera_type, self.camera_config)
        self.stream = _open_stream(self.client, self.camera_type, sync=False, config=self.camera_config)

    def is_open(self):
        return self.client is not None

    def stop(self):
        client, self.client = self.client, None
        if client is not None:
            client.stop()

    def get_frames(self) -> Generator[ImageFrame, None, None]:
        for frame in self.stream:
            yield _uncompress_if_needed(frame.data, self.is_compressed)


class SensorClientSyncedCamera(SyncedCamera):
    """The head cameras or the gripper's stereo camera, read through the Stretch Body Server."""

    def __init__(self, camera_type: RGBCameras, on_imu: Callable[[ImuSample], None] | None = None,
                 configs: dict[RGBCameras, RGBCameraConfig] | None = None):
        """`configs` opens some of the cameras with a configuration of their own, by camera."""
        configs = {configured_type.base: config for configured_type, config in (configs or {}).items()}
        self.client: SensorClient | None = SensorClient()
        self.is_gripper = camera_type.base == RGBCameras.gripper_rgbd
        left, right = ((RGBCameras.gripper_left, RGBCameras.gripper_right) if self.is_gripper
                       else (RGBCameras.left(), RGBCameras.right()))
        self.camera_types = [camera_type.matching_variant_of(camera) for camera in (left, right)]
        self.is_compressed = [_is_compressed(camera, configs.get(camera.base)) for camera in self.camera_types]
        self.streams = [_open_stream(self.client, camera, sync=True, config=configs.get(camera.base))
                        for camera in self.camera_types]
        if self.is_gripper:
            self.streams.append(self.client._stream(
                SensorStreams.camera_gripper_depth, sync=True, timeout=10.0,
                decoder=lambda payload, _: np.array(payload["depth"])))

        # Not synced, so that the center camera does not slow the left and right ones down to its own rate.
        self.center_type = self.center_stream = None
        if camera_type.base == RGBCameras.synced_left_right_center():
            self.center_type = camera_type.matching_variant_of(RGBCameras.center())
            self.is_center_compressed = _is_compressed(self.center_type, configs.get(self.center_type.base))
            self.center_stream = _open_stream(self.client, self.center_type, sync=False,
                                              config=configs.get(self.center_type.base))

        if on_imu is not None:
            imu_stream = self.client._stream(
                SensorStreams.imu_gripper, sync=False, timeout=10.0, decoder=lambda payload, _: payload)
            threading.Thread(target=_forward_imu, args=(imu_stream, on_imu), name="SensorClientImu", daemon=True).start()

        self.decoders = ThreadPoolExecutor(max_workers=3, thread_name_prefix="DecodeImage")
        self.center_being_decoded: Future | None = None

    def is_open(self):
        return self.client is not None

    def stop(self):
        client, self.client = self.client, None
        if client is not None:
            client.stop()
            self.decoders.shutdown(wait=False)

    def __del__(self):
        # The stream functions only drop their camera when they are closed. The IMU thread would keep the client alive.
        try:
            self.stop()
        except Exception:
            pass

    def get_frames(self) -> Generator[SyncedImageFrame, None, None]:
        for frames in zip(*self.streams):
            left, right = self.decoders.map(
                _uncompress_if_needed, [frame.data for frame in frames[:2]], self.is_compressed)

            if self.is_gripper:
                yield SyncedImageFrame(timestamp=right.timestamp, left=left, right=right, depth=frames[2].data)
                continue

            yield SyncedImageFrame(
                timestamp=frames[0].timestamp, left=left, right=right, center=self._next_center_frame())

    def _next_center_frame(self) -> ImageFrame | None:
        """The next center frame if one is ready. Decoding its 12 MP takes longer than the time between left and
        right frames, so it happens in the background."""
        if self.center_stream is None:
            return None
        center = None
        if self.center_being_decoded is not None and self.center_being_decoded.done():
            center, self.center_being_decoded = self.center_being_decoded.result(), None
        if self.center_being_decoded is None:
            frame = self.center_stream.poll()
            if frame is not None:
                self.center_being_decoded = self.decoders.submit(_uncompress_if_needed, frame.data, self.is_center_compressed)
        return center


def _forward_imu(stream: SensorStream[dict], on_imu: Callable[[ImuSample], None]):
    """Calls `on_imu` with every reading until the stream is closed."""
    try:
        for frame in stream:
            readings = frame.data
            offset = system_clock_offset()
            for timestamp, acceleration, angular_velocity, orientation in zip(
                    readings["timestamps"], readings["linear_acceleration"], readings["angular_velocity"],
                    readings["orientation"]):
                on_imu(ImuSample(timestamp - offset, acceleration.copy(), angular_velocity.copy(), orientation.copy()))
    except Exception:
        logger.exception("Stopped reading the gripper camera's IMU.")
