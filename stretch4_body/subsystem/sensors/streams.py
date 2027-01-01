"""The streams `SensorClient` offers, and the sensor channels each one is made of."""
import functools
import json
from dataclasses import dataclass
from enum import Enum, auto

LIDARS = ("left", "right")

CAMERA_CHANNELS = ("head_left", "head_right", "head_center", "gripper_left", "gripper_right")
"""The channels that are a camera of their own, which can be opened with an `RGBCameraConfig`. They are named
after the uncompressed `RGBCameras` member of that camera."""


class SensorStreams(Enum):
    """Every stream `SensorClient` offers. Its methods are named after these."""

    camera_left = auto()
    camera_right = auto()
    camera_center = auto()
    camera_left_right = auto()
    camera_left_right_center = auto()
    camera_gripper_left = auto()
    camera_gripper_right = auto()
    camera_gripper_depth = auto()
    imu_gripper = auto()
    lidar_left = auto()
    lidar_right = auto()
    lidar_both = auto()
    rgbd_left = auto()
    rgbd_right = auto()
    rgbd_center = auto()
    rgbd_gripper_left = auto()
    rgbd_gripper_right = auto()

    @property
    def channels(self) -> tuple[str, ...]:
        """The channels it is made of. The head RGB-D streams also need the lidars they are asked to use. See
        `StreamSpec.channels`."""
        return _STREAM_CHANNELS[self]

    @property
    def is_rgbd(self) -> bool:
        return self in RGBD_STREAMS

    @property
    def is_head_rgbd(self) -> bool:
        return self in HEAD_RGBD_STREAMS

    @property
    def is_lidar(self) -> bool:
        return self in LIDAR_STREAMS

    @property
    def is_image(self) -> bool:
        """Whether it delivers color images only, one per camera."""
        return all(channel in CAMERA_CHANNELS for channel in self.channels)


_STREAM_CHANNELS: dict[SensorStreams, tuple[str, ...]] = {
    SensorStreams.camera_left: ("head_left",),
    SensorStreams.camera_right: ("head_right",),
    SensorStreams.camera_center: ("head_center",),
    SensorStreams.camera_left_right: ("head_left", "head_right"),
    SensorStreams.camera_left_right_center: ("head_left", "head_right", "head_center"),
    SensorStreams.camera_gripper_left: ("gripper_left",),
    SensorStreams.camera_gripper_right: ("gripper_right",),
    SensorStreams.camera_gripper_depth: ("gripper_depth",),
    SensorStreams.imu_gripper: ("gripper_imu",),
    SensorStreams.lidar_left: ("lidar_left",),
    SensorStreams.lidar_right: ("lidar_right",),
    SensorStreams.lidar_both: ("lidar_left", "lidar_right"),
    SensorStreams.rgbd_left: ("head_left",),
    SensorStreams.rgbd_right: ("head_right",),
    SensorStreams.rgbd_center: ("head_center",),
    # The gripper's stereo depth is aligned to its right camera.
    SensorStreams.rgbd_gripper_left: ("gripper_left", "gripper_depth"),
    SensorStreams.rgbd_gripper_right: ("gripper_right", "gripper_depth"),
}

HEAD_RGBD_STREAMS = (SensorStreams.rgbd_left, SensorStreams.rgbd_right, SensorStreams.rgbd_center)
RGBD_STREAMS = HEAD_RGBD_STREAMS + (SensorStreams.rgbd_gripper_left, SensorStreams.rgbd_gripper_right)
LIDAR_STREAMS = (SensorStreams.lidar_left, SensorStreams.lidar_right, SensorStreams.lidar_both)


def device_of(channel: str) -> str:
    """The physical device behind a channel: "head", "gripper", "lidar_left" or "lidar_right"."""
    return channel if channel.startswith("lidar_") else channel.split("_")[0]


@dataclass(frozen=True)
class StreamSpec:
    """One requested stream, as the hub that serves it needs to know it."""

    stream: SensorStreams
    lidars: tuple[str, ...] = ()
    configs: tuple[tuple[str, str], ...] = ()
    """The cameras opened with a configuration of their own, as (channel, `RGBCameraConfig.to_dict()` in JSON)
    pairs sorted by channel. The others use the one in `CAMERA_CONFIGS`."""
    is_compressed: bool = False
    """Whether the stream wants its cameras captured as JPEG. A camera is captured as JPEG while any stream of it
    wants that, and raw otherwise, whatever `is_compressed` its configuration says. Streams of it that did not ask
    for JPEG then get the JPEG decoded."""

    def __post_init__(self):
        if not isinstance(self.stream, SensorStreams):
            raise ValueError(f"Unknown sensor stream {self.stream!r}. Expected one of {', '.join(s.name for s in SensorStreams)}.")
        if any(lidar not in LIDARS for lidar in self.lidars):
            raise ValueError(f"Unknown lidar in {self.lidars!r}. Expected {' or '.join(LIDARS)}.")
        if self.stream.is_head_rgbd != bool(self.lidars):
            raise ValueError("The head RGB-D streams need at least one lidar, and no other stream takes any. "
                             f"Got {self.name} with lidars={self.lidars!r}.")
        for channel, config in self.configs:
            if channel not in self.camera_channels:
                raise ValueError(f"A configuration for {channel} cannot be used with {self.name}, which streams "
                                 f"{' and '.join(self.camera_channels) or 'no camera that takes one'}.")
            if json.loads(config).get("camera_type") != channel:
                raise ValueError(f"The configuration given for {channel} is for another camera.")
        if len({channel for channel, _ in self.configs}) != len(self.configs):
            raise ValueError(f"{self.name} was given more than one configuration for the same camera.")
        if self.is_compressed and not self.camera_channels:
            raise ValueError(f"{self.name} has no camera to compress.")

    @property
    def name(self) -> str:
        return self.stream.name

    @property
    def channels(self) -> tuple[str, ...]:
        return self.stream.channels + tuple(f"lidar_{lidar}" for lidar in self.lidars)

    @property
    def camera_channels(self) -> tuple[str, ...]:
        """The channels of this stream that a configuration applies to."""
        return tuple(channel for channel in self.channels if channel in CAMERA_CHANNELS)

    @property
    def pinned_camera_channels(self) -> tuple[str, ...]:
        """The cameras this stream needs in a particular configuration: its own, or else the one in `CAMERA_CONFIGS`.

        An RGB-D stream without a configuration of its own for a camera takes that camera as it is already open, so
        that adding depth to a camera that is streaming uses the same images instead of reopening it. Only while no
        other stream needs it is the camera opened with the one in `CAMERA_CONFIGS`."""
        if not self.stream.is_rgbd:
            return self.camera_channels
        return tuple(channel for channel in self.camera_channels if self.config_of(channel) is not None)

    def config_of(self, channel: str) -> str | None:
        """The configuration asked for `channel`, or None for the one in `CAMERA_CONFIGS`."""
        return dict(self.configs).get(channel)

    @property
    def compressed_channels(self) -> frozenset[str]:
        """The channels this stream wants captured as JPEG."""
        return frozenset(self.camera_channels) if self.is_compressed else frozenset()

    @functools.cached_property
    def key(self) -> str:
        """Names the stream's payload, which streams with the same key share. Streams that differ only in
        `is_compressed` get the same payload. Streams that differ in how their images are rotated do not, since the
        rotation comes with the payload (`rotate_k`)."""
        rotations = ",".join(f"{channel}:{json.loads(config).get('rotate_number_of_times')}"
                             for channel, config in self.configs)
        return f"{self.name}|{','.join(self.lidars)}|{rotations}"

    def to_dict(self) -> dict:
        return {"name": self.name, "lidars": list(self.lidars),
                "configs": [list(pair) for pair in self.configs], "is_compressed": self.is_compressed}

    @classmethod
    def from_dict(cls, data: dict) -> "StreamSpec":
        name = str(data["name"])
        if name not in SensorStreams.__members__:
            raise ValueError(f"Unknown sensor stream {name!r}. Is stretch4_body up to date on both computers?")
        return cls(stream=SensorStreams[name], lidars=tuple(data["lidars"]),
                   configs=tuple((str(channel), str(config)) for channel, config in data.get("configs", [])),
                   is_compressed=bool(data.get("is_compressed", False)))
