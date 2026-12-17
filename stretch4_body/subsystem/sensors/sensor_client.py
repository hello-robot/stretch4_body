"""`robot.sensors`: Python generators for the robot's cameras, lidars, RGB-D and IMU, synced to joint states."""
import atexit
import functools
import itertools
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
    SyncedLidarFrame,
)
from stretch4_body.subsystem.sensors.streams import StreamSpec

if TYPE_CHECKING:
    from stretch4_body.subsystem.sensors.server_connection import ReceivedBundle

logger = logging.getLogger(__name__)

T = TypeVar("T")

MAX_SET_AGE_S = 5.0
"""A stream that has not read the current synced set yet gets a new one instead if it is older than this."""


class SensorStream(Generator, Generic[T]):
    """A generator of `SensorFrame`s from one sensor. `SensorClient`'s methods return these.

    Unlike a generator function, it counts as requested as soon as it is created instead of on the first
    `next()`. So when several streams are created and then read, the client already knows about all of
    them when it opens the first device.
    """

    def __init__(self, client: "SensorClient", spec: StreamSpec, group: "_SyncGroup", decoder: Callable[[dict, dict], T], timeout: float):
        self.spec = spec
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
        """Stops the stream. Its device closes a few seconds later, unless another stream uses it."""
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
            stream=stream.spec.name,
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
    - `use_ros`: Read the sensor's ROS 2 topic instead of opening the device. If the topic is not running,
      the node that publishes it is launched, and stopped again when the streams are.
    - `sync`: Match this stream with every other `sync=True` stream. They then all run at the rate of the
      slowest one. With `sync=False` the stream runs at its own rate. Either way, frames come with the
      joint states nearest to when they were captured.
    - `timeout`: Seconds to wait for a frame before raising `SensorTimeoutError`, not counting the time it
      takes to open the sensor.

    Devices open when the first frame is read, and close a few seconds after their last stream does. The
    Stretch Body Server owns them, so any number of programs can use the same sensor at once.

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

    def camera_left(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[ImageFrame]:
        """The left head camera."""
        return self._stream("camera_left", use_ros, sync, timeout, is_rotate)

    def camera_right(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[ImageFrame]:
        """The right head camera."""
        return self._stream("camera_right", use_ros, sync, timeout, is_rotate)

    def camera_center(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[ImageFrame]:
        """The 12 MP center head camera. Adding it while the other head cameras are streaming interrupts
        them for a few seconds, because the device has to be reopened."""
        return self._stream("camera_center", use_ros, sync, timeout, is_rotate)

    def camera_gripper_left(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[ImageFrame]:
        """The left camera of the gripper's stereo pair."""
        return self._stream("camera_gripper_left", use_ros, sync, timeout, is_rotate)

    def camera_gripper_right(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[ImageFrame]:
        """The right camera of the gripper's stereo pair."""
        return self._stream("camera_gripper_right", use_ros, sync, timeout, is_rotate)

    def camera_gripper_depth(self, *, use_ros: bool = False, sync: bool = True, timeout: float = 10.0) -> SensorStream[ImageFrame]:
        """The gripper's stereo depth map, in millimeters, aligned to `camera_gripper_right`."""
        return self._stream("camera_gripper_depth", use_ros, sync, timeout)

    # ------------------------------------------------------------------- IMU

    def imu_gripper(self, *, use_ros: bool = False, sync: bool = True, timeout: float = 10.0) -> SensorStream[ImuFrame]:
        """The 100 Hz IMU in the gripper camera. `frame.data.history` has the readings in between your frames.
        With `sync=True` it runs at the rate of your slowest stream, so use `sync=False` to react quickly."""
        return self._stream("imu_gripper", use_ros, sync, timeout)

    # ---------------------------------------------------------------- lidars

    def lidar_left(self, *, use_ros: bool = False, sync: bool = True, timeout: float = 10.0) -> SensorStream[LidarFrame]:
        """The left lidar."""
        return self._stream("lidar_left", use_ros, sync, timeout)

    def lidar_right(self, *, use_ros: bool = False, sync: bool = True, timeout: float = 10.0) -> SensorStream[LidarFrame]:
        """The right lidar."""
        return self._stream("lidar_right", use_ros, sync, timeout)

    def lidar_both(self, *, use_ros: bool = False, sync: bool = True, timeout: float = 10.0) -> SensorStream[SyncedLidarFrame]:
        """Both lidars, as pairs of sweeps from the same moment."""
        return self._stream("lidar_both", use_ros, sync, timeout)

    # ----------------------------------------------------------------- RGB-D

    def rgbd_left(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, use_left_lidar: bool = True, use_right_lidar: bool = True, timeout: float = 10.0) -> SensorStream[RGBDFrame]:
        """The left head camera with depth from the lidars."""
        return self._stream("rgbd_left", use_ros, sync, timeout, is_rotate, use_left_lidar, use_right_lidar)

    def rgbd_right(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, use_left_lidar: bool = True, use_right_lidar: bool = True, timeout: float = 10.0) -> SensorStream[RGBDFrame]:
        """The right head camera with depth from the lidars."""
        return self._stream("rgbd_right", use_ros, sync, timeout, is_rotate, use_left_lidar, use_right_lidar)

    def rgbd_center(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, use_left_lidar: bool = True, use_right_lidar: bool = True, timeout: float = 10.0) -> SensorStream[RGBDFrame]:
        """The center head camera with depth from the lidars. See `camera_center()` about opening it late."""
        return self._stream("rgbd_center", use_ros, sync, timeout, is_rotate, use_left_lidar, use_right_lidar)

    def rgbd_gripper_left(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[RGBDFrame]:
        """The gripper's left camera with its stereo depth, which is moved over from the right camera. Expect
        gaps where only one of the two cameras sees a surface."""
        return self._stream("rgbd_gripper_left", use_ros, sync, timeout, is_rotate)

    def rgbd_gripper_right(self, *, use_ros: bool = False, sync: bool = True, is_rotate: bool = True, timeout: float = 10.0) -> SensorStream[RGBDFrame]:
        """The gripper's right camera with its stereo depth."""
        return self._stream("rgbd_gripper_right", use_ros, sync, timeout, is_rotate)

    # -------------------------------------------------------------- internals

    def _stream(self, name: str, use_ros: bool, sync: bool, timeout: float, is_rotate: bool = True,
                use_left_lidar: bool = False, use_right_lidar: bool = False,
                decoder: Callable[[dict, dict], T] | None = None) -> SensorStream:
        """`decoder` turns a payload into `SensorFrame.data`, for code that needs something else than the usual frames."""
        lidars = tuple(side for side, used in (("left", use_left_lidar), ("right", use_right_lidar)) if used)
        spec = StreamSpec(name, use_ros=use_ros, lidars=lidars)
        # A stream that is not synced to the others is simply in a group by itself.
        group = self._sync_group if sync else _SyncGroup(self)
        if decoder is None:
            from stretch4_body.subsystem.sensors.payloads import decode_payload
            decoder = functools.partial(decode_payload, is_rotate)
        return SensorStream(self, spec, group, decoder, timeout)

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
