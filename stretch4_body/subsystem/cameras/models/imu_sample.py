from dataclasses import dataclass

import numpy as np


@dataclass
class ImuSample:
    """One reading of the gripper camera's IMU, in the camera's optical frame: x right, y down, z forward."""

    timestamp: float
    """When it was measured, on the same clock as `ImageFrame.timestamp`."""
    linear_acceleration: np.ndarray
    """m/s^2, with gravity removed."""
    angular_velocity: np.ndarray
    """rad/s"""
    orientation: np.ndarray
    """[x, y, z, w] quaternion that rotates vectors in the optical frame into a world frame whose z axis is up.
    The world frame's heading is arbitrary and drifts slowly, since the magnetometer is not used: the gripper's
    motors are too close to it."""
