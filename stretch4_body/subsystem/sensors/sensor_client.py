"""`robot.sensors`: Python generators for the robot's cameras, lidars, RGB-D and IMU, synced to joint states."""
import atexit
import functools
import itertools
import json
import logging
import threading
import time
import uuid
import weakref
from collections.abc import Callable, Generator
from typing import TYPE_CHECKING, Generic, TypeVar

from stretch4_body.subsystem.sensors.frames import (
    ImageFrame,
    ImuFrame,
    LidarFrame,
    RGBDFrame,
    SensorFrame,
    SyncedImageFrame,
    SyncedLidarFrame,
)
from stretch4_body.subsystem.sensors.streams import CAMERA_CHANNELS, LIDARS, SensorStreams, StreamSpec

if TYPE_CHECKING:
    from stretch4_body.subsystem.cameras.detectors.detector_ai_models import AIModelWrapper
    from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
    from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig
    from stretch4_body.subsystem.sensors.server_connection import ReceivedBundle

logger = logging.getLogger(__name__)

T = TypeVar("T")

COMPRESSED_SUFFIX = "_compressed"
"""The `SensorClient` methods that keep images compressed end with this, as `RGBCameras` members do."""

MAX_SET_AGE_S = 5.0
"""A stream that has not read the current synced set yet gets a new one instead if it is older than this."""


class SensorStream(Generator, Generic[T]):
    """A generator of `SensorFrame`s from one sensor. `SensorClient`'s methods return these.

    Unlike a generator function, it counts as requested as soon as it is created instead of on the first
    `next()`. So when several streams are created and then read, the client already knows about all of
    them when it opens the first device.
    """

    def __init__(self, client: "SensorClient", spec: StreamSpec, group: "_SyncGroup", decoder: Callable[[dict, dict], T], timeout: float, name: str | None = None):
        self.spec = spec
        self.name = name or spec.name
        """What `SensorFrame.stream` says, which is the name of the `SensorClient` method."""
        self._client = client
        self._group = group
        self._decoder = decoder
        self._timeout = timeout
        group.start_over(spec)
        self._last_sync_id = group.sync_id  # The set the others already have is not new to this stream either.
        self._id = client._register(spec, group)

    def send(self, value) -> SensorFrame[T]:
        return self._next(block=True)

    def poll(self) -> SensorFrame[T] | None:
        """Like `next()`, but returns None instead of waiting if there is no new frame yet. Call it at least
        once a second, or frames stop being fetched in the background. Meant for `sync=False` streams."""
        return self._next(block=False)

    def _next(self, block: bool) -> SensorFrame[T] | None:
        if not self._client._is_registered(self._id):
            raise StopIteration
        try:
            return self._group.next_frame(self, block)
        except Exception:
            if not self._client._is_registered(self._id):
                raise StopIteration from None  # Closed by another thread while waiting.
            raise

    def throw(self, typ, val=None, tb=None):
        self.close()
        if val is None:
            val = typ() if isinstance(typ, type) else typ
        raise val.with_traceback(tb) if tb is not None else val

    def close(self):
        """Stops the stream. Its device closes after `robot.server.sensor_idle_close_s`, unless another stream uses it."""
        self._client._unregister(self._id)

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass  # Creating it failed, or the interpreter is shutting down.


class _SyncGroup:
    """Streams that are read together. Every one of them returns its part of the same set of frames."""

    _ids = itertools.count()

    def __init__(self, client: "SensorClient"):
        self.id = next(self._ids)
        self.sync_id = 0
        self._client = weakref.proxy(client)
        self._lock = threading.RLock()
        self._bundle: "ReceivedBundle | None" = None
        self._received_at = 0.0
        self._decoded: dict = {}

    def start_over(self, spec: StreamSpec):
        """Forgets how far the IMU was read, so a new stream does not begin with the history since an older one."""
        bundle = self._bundle
        if bundle is not None:
            # Replaced in one step instead of locking, since another thread may hold the lock while it waits for a frame.
            bundle.cursor = {channel: timestamp for channel, timestamp in bundle.cursor.items()
                             if not (channel in spec.channels and channel.endswith("_imu"))}

    def next_frame(self, stream: SensorStream, block: bool = True) -> SensorFrame | None:
        with self._lock:
            # The first stream to come back for more moves the group on to a new set, and the others then
            # pick up their part of it. That is what keeps `zip()` over several streams in sync.
            key = stream.spec.key
            if (self._bundle is None
                    or key not in self._bundle.payloads
                    or stream._last_sync_id == self.sync_id
                    or time.monotonic() - self._received_at > MAX_SET_AGE_S):
                after = self._bundle.cursor if self._bundle is not None else {}
                bundle = self._client._next_bundle(self, after, stream._timeout, block)
                if bundle is None:
                    return None
                self._bundle = bundle
                self._received_at = time.monotonic()
                self._decoded = {}
                self.sync_id += 1
            stream._last_sync_id = self.sync_id
            bundle, decoded, sync_id = self._bundle, self._decoded, self.sync_id

        return SensorFrame(
            stream=stream.name,
            timestamp=bundle.timestamps[key],
            data=stream._decoder(bundle.payloads[key], decoded),
            joint_states={name: dict(value) if isinstance(value, dict) else value
                          for name, value in bundle.joint_states.items()},
            sync_id=sync_id,
            sync_offset_s=bundle.timestamps[key] - bundle.timestamp,
            robot_id=bundle.robot_id,
        )


class SensorClient:
    """Streams the robot's cameras and lidars as Python generators, along with matching joint states.

    Usage:
    ```
    with RobotClient() as robot:
        for frame in robot.sensors.camera_left():
            print(frame.data.image.shape, frame.joint_states["lift"]["pos"])
    ```

    Read several streams in lockstep with `zip()`. Frames that come out together were captured together:
    ```
    for left, gripper, lidar in zip(
        robot.sensors.camera_left(), robot.sensors.rgbd_gripper_right(), robot.sensors.lidar_both()
    ):
        ...
    ```

    Every stream takes:
    - `sync`: Match this stream with every other `sync=True` stream. They then all run at the rate of the
      slowest one. With `sync=False` the stream runs at its own rate. Either way, frames come with the
      joint states nearest to when they were captured.
    - `timeout`: Seconds to wait for a frame before raising `SensorTimeoutError`, not counting the time it
      takes to open the sensor.

    The camera streams also take the options of the `stream_*_camera()` functions in `subsystem.cameras`:
    - `config` (or `configs`, by camera, for the streams of several cameras): Open the camera with an
      `RGBCameraConfig` of your own, e.g. `RGBCameras.head_left.config_with(fps=15)`. A camera can only be
      open with one configuration, so this raises `SensorError` while another stream, also in another
      program, uses the camera with a different one.
    - `is_rotate`, `is_rectify`, `is_crop`, `ai_models_to_use`, `detect_aruco_marker_size`: Processing done
      in your program. Rectifying and ArUco poses use the camera calibration of the computer it runs on.
    - `is_run_pipeline`: False skips all of the processing above, so the images are as the camera captured
      them. The `*_compressed()` streams then keep the JPEG bitstream (`ImageFrame.is_compressed()`), which
      is cheap to pass on, and `ImageFrame.uncompress()` decodes it.

    The RGB-D streams take `config` too. Without one, they use the camera as it is already open, with the
    configuration of the streams using it, also in other programs. So adding depth to a camera that is
    streaming uses its images instead of reopening it. Only a camera that no other stream uses is opened with
    its default configuration. Head RGB-D still needs the camera at its calibrated resolution.

    Devices open when the first frame is read, and close once no stream has used them for
    `robot.server.sensor_idle_close_s` (60 s by default, in the robot parameters). The
    Stretch Body Server owns them, so any number of programs can use the same sensor at once.

    A camera is captured as JPEG, encoded on the camera, while any `*_compressed()` stream of it is open, in
    any program. The streams of it without `_compressed` then get that JPEG decoded, so their images have been
    through JPEG compression at the configuration's `jpeg_quality`. While no stream wants it compressed, it is
    captured raw. The camera reopens when that changes, which takes a few seconds. A client on another computer
    (`ip_address`) always asks for JPEG, since raw images are too much for the network.

    `ip_address` is the robot to connect to, or None for this computer. A `SensorClient` also works without
    a `RobotClient`, and on computers that are not set up as a robot.
    """

    def __init__(self, ip_address: str | None = None):
        self.ip_address = ip_address
        self._owner = uuid.uuid4().hex
        self._lock = threading.RLock()
        """Reentrant because garbage collecting a stream takes it, and that can happen while it is held."""
        self._streams: dict[int, tuple[StreamSpec, _SyncGroup]] = {}
        self._next_id = 0
        self._connection = None
        self._sync_group = _SyncGroup(self)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()

    def stop(self):
        """Ends every stream and closes the sensors. Streams created after this open them again."""
        with self._lock:
            self._streams.clear()
            connection, self._connection = self._connection, None
            self._sync_group = _SyncGroup(self)
        if connection is not None:
            atexit.unregister(connection.stop)
            connection.stop()

    def __del__(self):
        try:
            self.stop()
        except Exception:
            pass

    # --------------------------------------------------------------- cameras

    def camera_left(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The left head camera."""
        return self._start_camera(SensorStreams.camera_left, is_compressed=False, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_right(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The right head camera."""
        return self._start_camera(SensorStreams.camera_right, is_compressed=False, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_center(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The 12 MP center head camera. Adding it while the other head cameras are streaming interrupts
        them for a few seconds, because the device has to be reopened."""
        return self._start_camera(SensorStreams.camera_center, is_compressed=False, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_left_right(self, *, configs: "dict[RGBCameras, RGBCameraConfig]|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[SyncedImageFrame]:
        """The left and right head cameras, as pairs of images captured together."""
        return self._start_camera(SensorStreams.camera_left_right, is_compressed=False, configs=configs, is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_left_right_center(self, *, configs: "dict[RGBCameras, RGBCameraConfig]|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[SyncedImageFrame]:
        """The left, right and center head cameras, as sets of images captured together. It runs at the rate
        of the center camera, which is slower. To keep left and right at their own rate, zip `camera_left_right()`
        with `camera_center(sync=False)` and use the center's `poll()`. `is_crop` leaves the center image whole."""
        return self._start_camera(SensorStreams.camera_left_right_center, is_compressed=False, configs=configs, is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_gripper_left(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The left camera of the gripper's stereo pair."""
        return self._start_camera(SensorStreams.camera_gripper_left, is_compressed=False, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_gripper_right(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The right camera of the gripper's stereo pair."""
        return self._start_camera(SensorStreams.camera_gripper_right, is_compressed=False, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_gripper_depth(self, *, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The gripper's stereo depth map, in millimeters, aligned to `camera_gripper_right`."""
        return self._stream(SensorStreams.camera_gripper_depth, sync, timeout)

    # The compressed twins of the streams above, as `stream_*_camera_compressed()` are of `stream_*_camera()`.
    # They differ only with `is_run_pipeline=False`, which keeps the JPEG bitstream instead of decoding it.

    def camera_left_compressed(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The left head camera, as JPEG."""
        return self._start_camera(SensorStreams.camera_left, is_compressed=True, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_right_compressed(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The right head camera, as JPEG."""
        return self._start_camera(SensorStreams.camera_right, is_compressed=True, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_center_compressed(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The center head camera, as JPEG. See `camera_center()` about opening it late."""
        return self._start_camera(SensorStreams.camera_center, is_compressed=True, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_left_right_compressed(self, *, configs: "dict[RGBCameras, RGBCameraConfig]|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[SyncedImageFrame]:
        """The left and right head cameras, as JPEG."""
        return self._start_camera(SensorStreams.camera_left_right, is_compressed=True, configs=configs, is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_left_right_center_compressed(self, *, configs: "dict[RGBCameras, RGBCameraConfig]|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[SyncedImageFrame]:
        """The left, right and center head cameras, as JPEG. See `camera_left_right_center()` about its rate."""
        return self._start_camera(SensorStreams.camera_left_right_center, is_compressed=True, configs=configs, is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_gripper_left_compressed(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The left camera of the gripper's stereo pair, as JPEG."""
        return self._start_camera(SensorStreams.camera_gripper_left, is_compressed=True, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    def camera_gripper_right_compressed(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, is_rectify: bool=False, is_crop: bool=False, ai_models_to_use: "list[AIModelWrapper]|None"=None, detect_aruco_marker_size: float|None=None, is_run_pipeline: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[ImageFrame]:
        """The right camera of the gripper's stereo pair, as JPEG."""
        return self._start_camera(SensorStreams.camera_gripper_right, is_compressed=True, configs=_configs_of(config), is_rotate=is_rotate, is_rectify=is_rectify, is_crop=is_crop, ai_models_to_use=ai_models_to_use, detect_aruco_marker_size=detect_aruco_marker_size, is_run_pipeline=is_run_pipeline, sync=sync, timeout=timeout)

    # ------------------------------------------------------------------- IMU

    def imu_gripper(self, *, sync: bool=True, timeout: float=10.0) -> SensorStream[ImuFrame]:
        """The 100 Hz IMU in the gripper camera. `frame.data.history` has the readings in between your frames.
        With `sync=True` it runs at the rate of your slowest stream, so use `sync=False` to react quickly."""
        return self._stream(SensorStreams.imu_gripper, sync, timeout)

    # ---------------------------------------------------------------- lidars

    def lidar_left(self, *, sync: bool=True, timeout: float=10.0) -> SensorStream[LidarFrame]:
        """The left lidar."""
        return self._stream(SensorStreams.lidar_left, sync, timeout)

    def lidar_right(self, *, sync: bool=True, timeout: float=10.0) -> SensorStream[LidarFrame]:
        """The right lidar."""
        return self._stream(SensorStreams.lidar_right, sync, timeout)

    def lidar_both(self, *, sync: bool=True, timeout: float=10.0) -> SensorStream[SyncedLidarFrame]:
        """Both lidars, as pairs of sweeps from the same moment."""
        return self._stream(SensorStreams.lidar_both, sync, timeout)

    # ----------------------------------------------------------------- RGB-D

    def rgbd_left(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, use_left_lidar: bool=True, use_right_lidar: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[RGBDFrame]:
        """The left head camera with depth from the lidars."""
        return self._start_rgbd(SensorStreams.rgbd_left, config=config, is_rotate=is_rotate, use_left_lidar=use_left_lidar, use_right_lidar=use_right_lidar, sync=sync, timeout=timeout)

    def rgbd_right(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, use_left_lidar: bool=True, use_right_lidar: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[RGBDFrame]:
        """The right head camera with depth from the lidars."""
        return self._start_rgbd(SensorStreams.rgbd_right, config=config, is_rotate=is_rotate, use_left_lidar=use_left_lidar, use_right_lidar=use_right_lidar, sync=sync, timeout=timeout)

    def rgbd_center(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, use_left_lidar: bool=True, use_right_lidar: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[RGBDFrame]:
        """The center head camera with depth from the lidars. See `camera_center()` about opening it late."""
        return self._start_rgbd(SensorStreams.rgbd_center, config=config, is_rotate=is_rotate, use_left_lidar=use_left_lidar, use_right_lidar=use_right_lidar, sync=sync, timeout=timeout)

    def rgbd_gripper_left(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[RGBDFrame]:
        """The gripper's left camera with its stereo depth, which is moved over from the right camera. Expect
        gaps where only one of the two cameras sees a surface."""
        return self._start_rgbd(SensorStreams.rgbd_gripper_left, config=config, is_rotate=is_rotate, use_left_lidar=False, use_right_lidar=False, sync=sync, timeout=timeout)

    def rgbd_gripper_right(self, *, config: "RGBCameraConfig|None"=None, is_rotate: bool=True, sync: bool=True, timeout: float=10.0) -> SensorStream[RGBDFrame]:
        """The gripper's right camera with its stereo depth."""
        return self._start_rgbd(SensorStreams.rgbd_gripper_right, config=config, is_rotate=is_rotate, use_left_lidar=False, use_right_lidar=False, sync=sync, timeout=timeout)

    # -------------------------------------------------------------- internals

    def _start_camera(self, stream: SensorStreams, is_compressed: bool, configs: "dict[RGBCameras, RGBCameraConfig]|None", is_rotate: bool, is_rectify: bool, is_crop: bool, ai_models_to_use: "list[AIModelWrapper]|None", detect_aruco_marker_size: float|None, is_run_pipeline: bool, sync: bool, timeout: float) -> SensorStream:
        from stretch4_body.subsystem.sensors.payloads import ImageDecoder, ImageOptions

        options = ImageOptions(
            is_compressed=is_compressed,
            is_rotate=is_rotate,
            is_rectify=is_rectify,
            is_crop=is_crop,
            ai_models_to_use=tuple(ai_models_to_use or ()),
            detect_aruco_marker_size=detect_aruco_marker_size,
            is_run_pipeline=is_run_pipeline,
        )
        name = f"{stream.name}{COMPRESSED_SUFFIX}" if is_compressed else stream.name
        return self._stream(stream, sync, timeout, configs=configs, decoder=ImageDecoder(options), name=name,
                            is_compressed=is_compressed)

    def _start_rgbd(self, stream: SensorStreams, config: "RGBCameraConfig|None", is_rotate: bool, use_left_lidar: bool, use_right_lidar: bool, sync: bool, timeout: float) -> SensorStream[RGBDFrame]:
        return self._stream(stream, sync, timeout, is_rotate=is_rotate, use_left_lidar=use_left_lidar, use_right_lidar=use_right_lidar, configs=_configs_of(config))

    def _stream(self, stream: SensorStreams, sync: bool, timeout: float, is_rotate: bool = True,
                use_left_lidar: bool = False, use_right_lidar: bool = False,
                configs: "dict[RGBCameras, RGBCameraConfig] | None" = None,
                decoder: Callable[[dict, dict], T] | None = None, name: str | None = None,
                is_compressed: bool = False) -> SensorStream:
        """`decoder` turns a payload into `SensorFrame.data`, for code that needs something else than the usual
        frames. `name` is what the frames say they came from, if not `stream`. `is_compressed` asks for the
        cameras to be captured as JPEG. See `StreamSpec.is_compressed`."""
        lidars = tuple(side for side, used in zip(LIDARS, (use_left_lidar, use_right_lidar)) if used)
        has_camera = any(channel in CAMERA_CHANNELS for channel in stream.channels)
        # Across the network, raw images would take far more bandwidth than there is.
        is_compressed = has_camera and (is_compressed or self.ip_address is not None)
        spec = StreamSpec(stream, lidars=lidars, configs=_spec_configs(configs), is_compressed=is_compressed)
        # A stream that is not synced to the others is simply in a group by itself.
        group = self._sync_group if sync else _SyncGroup(self)
        if decoder is None:
            from stretch4_body.subsystem.sensors.payloads import decode_payload
            decoder = functools.partial(decode_payload, is_rotate)
        return SensorStream(self, spec, group, decoder, timeout, name=name)

    def _register(self, spec: StreamSpec, group: _SyncGroup) -> int:
        with self._lock:
            self._next_id += 1
            self._streams[self._next_id] = (spec, group)
            self._update_lease()
            return self._next_id

    def _unregister(self, stream_id: int):
        with self._lock:
            if self._streams.pop(stream_id, None) is not None:
                self._update_lease()

    def _is_registered(self, stream_id: int) -> bool:
        return stream_id in self._streams

    def _specs(self, group: _SyncGroup | None = None) -> list[StreamSpec]:
        """The distinct streams requested, in one group or overall."""
        with self._lock:
            return list(dict.fromkeys(spec for spec, g in self._streams.values() if group is None or g is group))

    def _update_lease(self):
        if self._connection is not None:
            self._connection.set_streams(self._specs())

    def _next_bundle(self, group: _SyncGroup, after: dict[str, float], timeout: float, block: bool) -> "ReceivedBundle | None":
        with self._lock:
            if self._connection is None:
                from stretch4_body.subsystem.sensors.server_connection import ServerConnection

                self._connection = ServerConnection(self._owner, self.ip_address)
                atexit.register(self._connection.stop)
                self._update_lease()
            connection = self._connection
        return connection.next_bundle(group.id, self._specs(group), after, timeout, block)


def _configs_of(config: "RGBCameraConfig|None") -> "dict[RGBCameras, RGBCameraConfig]|None":
    """The `configs` of a stream of one camera, from its `config`."""
    return None if config is None else {config.camera_type: config}


def _spec_configs(configs: "dict[RGBCameras, RGBCameraConfig]|None") -> tuple[tuple[str, str], ...]:
    """`configs` as `StreamSpec.configs`. The channels are named after the uncompressed cameras."""
    pairs = []
    for camera_type, config in (configs or {}).items():
        if config.camera_type.base != camera_type.base:
            raise ValueError(f"The configuration given for {camera_type.name} is for {config.camera_type.name}.")
        pairs.append((camera_type.base.name, json.dumps(config.to_dict(), sort_keys=True)))
    return tuple(sorted(pairs))
