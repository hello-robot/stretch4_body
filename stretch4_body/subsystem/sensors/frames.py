"""What the `SensorClient` generators yield.

Attribute names match `subsystem.cameras` (`ImageFrame`, `RGBDFrame`) and `stretch4_pyhesai_wrapper`
(`LidarPointCloudFrame`), but these classes do not import either. A workstation receiving frames from
a robot has no fleet directory, and importing `subsystem.cameras` requires one.

Every `timestamp` here is when the sensor captured the data, in seconds on the robot's system clock
(comparable to `time.time()` on the robot).
"""
from dataclasses import dataclass, field
from typing import Generic, TypeVar

import numpy as np

T = TypeVar("T")


@dataclass
class ImageFrame:
    camera: str
    """e.g. "head_left" or "gripper_right"."""
    timestamp: float
    frame_number: int | None
    """The camera's own sequence number, so a gap means frames were skipped."""
    image: np.ndarray
    """BGR and upright, unless the stream was opened with `is_rotate=False`. For `camera_gripper_depth`,
    a uint16 depth map in millimeters where 0 is no reading."""
    image_raw: np.ndarray
    """The image as the sensor captured it, not rotated. Read-only, since streams can share it."""
    compression_format: str = ""
    """"jpeg" when `image` and `image_raw` are still the JPEG bitstream, which is what `*_compressed()` streams
    opened with `is_run_pipeline=False` deliver. Empty once decoded."""
    ai_model_results: list | None = None
    """What each of the stream's `ai_models_to_use` found, in the same order."""

    def is_compressed(self) -> bool:
        return self.compression_format != ""

    def uncompress(self) -> np.ndarray:
        """Decodes a compressed frame in place, and returns the image. It stays as the sensor captured it, not rotated."""
        if self.is_compressed():
            import cv2

            raw = cv2.imdecode(np.asarray(self.image_raw), cv2.IMREAD_COLOR)
            if raw is None:
                raise RuntimeError(f"Could not decode an image from {self.camera}.")
            raw.flags.writeable = False
            self.image, self.image_raw, self.compression_format = raw.copy(), raw, ""
        return self.image


@dataclass
class SyncedImageFrame:
    """Head camera images captured together, from `camera_left_right()` or `camera_left_right_center()`."""

    timestamp: float
    """When the left image was captured."""
    left: ImageFrame
    right: ImageFrame
    center: ImageFrame | None = None


@dataclass
class LidarFrame:
    lidar: str
    """"left" or "right"."""
    timestamp: float
    """The middle of the 0.1 s sweep."""
    points: np.ndarray
    """(N, 3) float32 meters in the lidar's own frame, `lidar_<left|right>_link` in the URDF. A point at
    exactly (0, 0, 0) had no return."""
    intensity: np.ndarray


@dataclass
class SyncedLidarFrame:
    timestamp: float
    left: LidarFrame
    right: LidarFrame


@dataclass
class ImuHistory:
    """IMU readings in the order they were taken. Each array has one row per reading."""

    timestamps: np.ndarray
    linear_acceleration: np.ndarray
    angular_velocity: np.ndarray
    orientation: np.ndarray


@dataclass
class ImuFrame:
    """The gripper camera's IMU, as seen from the gripper: x points forward, y left and z up."""

    timestamp: float
    linear_acceleration: np.ndarray
    """m/s^2, with gravity removed."""
    angular_velocity: np.ndarray
    """rad/s"""
    orientation: np.ndarray
    """[x, y, z, w] quaternion of the gripper in a world frame whose z axis is up. The heading is relative and
    drifts slowly, since no compass is used, but the tilt is absolute."""
    gravity: np.ndarray
    """m/s^2. The reaction to gravity, so it points up: (0, 0, 9.8) when the gripper is level."""
    history: ImuHistory
    """Every reading since your previous frame, up to 10 s back. The last row is this frame. The IMU is faster
    than most loops, so look here for short events such as bumps."""


@dataclass
class RGBDFrame:
    camera: str
    timestamp: float
    image_frame: ImageFrame
    depth_image: np.ndarray
    """float32 meters, 0 where there is no depth. Aligned to `image_frame.image_raw`, so not rotated."""
    pointcloud: np.ndarray
    """(N, 3) float32 meters in the camera's optical frame. There is one point for each pixel that has depth, in
    the order of `np.nonzero(depth_image)`, so a mask over the image can be used to select points."""
    pointcloud_colors: np.ndarray
    """(N, 3) uint8 RGB."""
    camera_matrix: np.ndarray
    """Intrinsics of `image_frame.image_raw`."""
    distortion_coefficients: np.ndarray
    is_fisheye: bool
    """Whether the distortion coefficients are for OpenCV's fisheye model."""
    pointcloud_base: np.ndarray | None = None
    """(N, 3) float32 meters in `base_footprint`. Head cameras only: the gripper camera moves with the arm."""
    T_base_to_cam: np.ndarray | None = None
    """4x4 transform from `base_footprint` to the camera's optical frame. Head cameras only."""
    T_base_link_to_footprint: np.ndarray | None = None
    """4x4 transform from `base_link` to `base_footprint`, for use with kinematics that are relative to
    `base_link`. It is calibrated, so it differs between robots. Head cameras only."""
    lidars: tuple[str, ...] = ()
    """The lidars the depth came from. Empty for the gripper, whose depth is stereo."""


@dataclass
class SensorFrame(Generic[T]):
    stream: str
    """The generator this came from, e.g. "camera_left"."""
    timestamp: float
    data: T
    """An `ImageFrame`, `SyncedImageFrame`, `LidarFrame`, `SyncedLidarFrame`, `RGBDFrame` or `ImuFrame`."""
    joint_states: dict = field(repr=False)
    """Your own copy of the joint states nearest to when this set of frames was captured. Uses the names
    of `robot.status`, e.g. `joint_states["lift"]["pos"]`, plus a "timestamp"."""
    sync_id: int = 0
    """Frames from different `sync=True` streams with the same `sync_id` belong together."""
    sync_offset_s: float = 0.0
    """How much later (positive) or earlier this was captured than the instant its set is synced to."""
    robot_id: str | None = None
    """The robot this came from, e.g. "stretch-se4-4001"."""
