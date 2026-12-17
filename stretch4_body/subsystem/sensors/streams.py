"""The streams `SensorClient` offers, and the sensor channels each one is made of."""
from dataclasses import dataclass

LIDARS = ("left", "right")

STREAM_CHANNELS: dict[str, tuple[str, ...]] = {
    "camera_left": ("head_left",),
    "camera_right": ("head_right",),
    "camera_center": ("head_center",),
    "camera_gripper_left": ("gripper_left",),
    "camera_gripper_right": ("gripper_right",),
    "camera_gripper_depth": ("gripper_depth",),
    "imu_gripper": ("gripper_imu",),
    "lidar_left": ("lidar_left",),
    "lidar_right": ("lidar_right",),
    "lidar_both": ("lidar_left", "lidar_right"),
    # The head RGB-D streams also need the lidars they are asked to use. See StreamSpec.channels.
    "rgbd_left": ("head_left",),
    "rgbd_right": ("head_right",),
    "rgbd_center": ("head_center",),
    # The gripper's stereo depth is aligned to its right camera.
    "rgbd_gripper_left": ("gripper_left", "gripper_depth"),
    "rgbd_gripper_right": ("gripper_right", "gripper_depth"),
}

HEAD_RGBD_STREAMS = ("rgbd_left", "rgbd_right", "rgbd_center")

ROS_PREFIX = "ros:"
"""Channels read over ROS 2 are kept apart from the same channels read directly."""


def device_of(channel: str) -> str:
    """The physical device behind a channel: "head", "gripper", "lidar_left" or "lidar_right"."""
    name = channel.removeprefix(ROS_PREFIX)
    return name if name.startswith("lidar_") else name.split("_")[0]


@dataclass(frozen=True)
class StreamSpec:
    """One requested stream, as the hub that serves it needs to know it."""

    name: str
    use_ros: bool = False
    lidars: tuple[str, ...] = ()

    def __post_init__(self):
        if self.name not in STREAM_CHANNELS:
            raise ValueError(f"Unknown sensor stream {self.name!r}. Expected one of {', '.join(STREAM_CHANNELS)}.")
        if any(lidar not in LIDARS for lidar in self.lidars):
            raise ValueError(f"Unknown lidar in {self.lidars!r}. Expected {' or '.join(LIDARS)}.")
        if (self.name in HEAD_RGBD_STREAMS) != bool(self.lidars):
            raise ValueError("The head RGB-D streams need at least one lidar, and no other stream takes any. "
                             f"Got {self.name} with lidars={self.lidars!r}.")

    @property
    def channels(self) -> tuple[str, ...]:
        names = STREAM_CHANNELS[self.name] + tuple(f"lidar_{lidar}" for lidar in self.lidars)
        return tuple(ROS_PREFIX + name for name in names) if self.use_ros else names

    @property
    def key(self) -> str:
        return f"{self.name}|{'ros' if self.use_ros else 'direct'}|{','.join(self.lidars)}"

    def to_dict(self) -> dict:
        return {"name": self.name, "use_ros": self.use_ros, "lidars": list(self.lidars)}

    @classmethod
    def from_dict(cls, data: dict) -> "StreamSpec":
        return cls(name=str(data["name"]), use_ros=bool(data["use_ros"]), lidars=tuple(data["lidars"]))
