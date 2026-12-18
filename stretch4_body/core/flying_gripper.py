"""
Flying gripper control: moves the gripper through space, using the base, lift, arm and wrist together.

With a RobotClient, use it as `robot.end_of_arm.gripper.task_control`, such as
`robot.end_of_arm.gripper.task_control.move_to_pose()`. Gamepad teleop uses it for its flying gripper mapping.

The math is in stretch4_kinematics. This module gives it the robot's status and limits, and sends its velocities.
"""
from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Sequence

import numpy as np
from scipy.spatial.transform import Rotation

from stretch4_body.core import gamepad_joints
from stretch4_kinematics.controllers import (
    FlyingGripperTrackingController,
    FlyingGripperTrackingState,
    FlyingGripperVelocityController,
)
from stretch4_kinematics.kinematic_models import ToolFrameKinematics
from stretch4_kinematics.state import StretchJointPositions, StretchJointVelocities

if TYPE_CHECKING:
    from stretch4_body.robot.robot import Robot
    from stretch4_body.robot.robot_client import RobotClient

FLYING_GRIPPER_FRAME = "tool_attachment_site_link"
"""The frame that is moved by default: where the tool is mounted on the wrist. X is forward, Y left and Z up."""

GRASP_CENTER_FRAME = "grasp_center_link"
"""The frame that is moved with use_tool_attachment_site=False: the grasp center of the tool, if it has one."""

WRIST_JOINTS = ("wrist_yaw", "wrist_pitch", "wrist_roll")

# Wrist joints have no velocity control. They are sent this far ahead of where they are, and slowed to the wanted speed.
WRIST_LOOKAHEAD_S = 1 / 3

CONTROL_RATE_HZ = 30.0
MOTION_PROFILES = ("slow", "default", "fast", "max")

# How move_to_pose() slows down near the pose: a gain in 1/s, and decelerations that the joints can follow.
POSE_GAIN = 1.5
POSE_DECELERATION_M_S2 = 0.2
POSE_DECELERATION_RAD_S2 = 1.0

# move_to_pose() gives up after this long without getting closer, or as soon as it is this much further away.
NO_PROGRESS_S = 2.0
MAX_RETREAT_M = 0.10
MAX_RETREAT_RAD = np.radians(20.0)


@dataclass
class FlyingGripperCommands:
    """How each joint is commanded: its speed and acceleration limits, and gamepad teleop's precision mode."""
    base: gamepad_joints.CommandBase
    lift: gamepad_joints.CommandLift
    arm: gamepad_joints.CommandArm
    wrist_yaw: gamepad_joints.CommandWristYaw
    wrist_pitch: gamepad_joints.CommandWristPitch
    wrist_roll: gamepad_joints.CommandWristRoll

    @classmethod
    def for_motion_profile(cls, motion_profile: str) -> FlyingGripperCommands:
        """Commands with the speeds and accelerations of 'slow', 'default', 'fast' or 'max' in the robot's parameters."""
        if motion_profile not in MOTION_PROFILES:
            raise ValueError(f"Unknown motion profile {motion_profile!r}. Use one of {', '.join(MOTION_PROFILES)}.")
        return cls(
            base=gamepad_joints.CommandBase(motion_profile, motion_profile),
            lift=gamepad_joints.CommandLift(motion_profile),
            arm=gamepad_joints.CommandArm(motion_profile),
            wrist_yaw=gamepad_joints.CommandWristYaw(motion_profile=motion_profile),
            wrist_pitch=gamepad_joints.CommandWristPitch(motion_profile=motion_profile),
            wrist_roll=gamepad_joints.CommandWristRoll(motion_profile=motion_profile),
        )

    def velocity_limits(self) -> StretchJointVelocities:
        """The highest speed of each joint, in m/s and rad/s."""
        vel_xy, _, _, _ = self.base._get_motion_params(is_rotating=False)
        _, _, vel_w, _ = self.base._get_motion_params(is_rotating=True)
        return StretchJointVelocities(
            base_x=vel_xy,
            base_y=vel_xy,
            base_theta=vel_w,
            lift=self.lift.max_linear_vel,
            arm=self.arm.max_linear_vel,
            wrist_yaw=self.wrist_yaw.max_vel,
            wrist_pitch=self.wrist_pitch.max_vel,
            wrist_roll=self.wrist_roll.max_vel,
        )

    def accelerations(self) -> StretchJointVelocities:
        """The acceleration of each joint, in m/s^2 and rad/s^2."""
        _, accel_xy, _, _ = self.base._get_motion_params(is_rotating=False)
        _, _, _, accel_w = self.base._get_motion_params(is_rotating=True)
        return StretchJointVelocities(
            base_x=accel_xy,
            base_y=accel_xy,
            base_theta=accel_w,
            lift=self.lift.acc,
            arm=self.arm.acc,
            wrist_yaw=self.wrist_yaw.acc,
            wrist_pitch=self.wrist_pitch.acc,
            wrist_roll=self.wrist_roll.acc,
        )


class FlyingGripper:
    """
    Moves the gripper through space, for a Robot or a RobotClient.

    Except for move_to_pose(), methods work like the velocity commands of single joints: they use the robot's latest
    pulled status, only queue commands, and have to be repeated. The base, lift and arm stop by themselves about 1
    second after the last command that was pushed, and the wrist within WRIST_LOOKAHEAD_S.

    ```
    task_control = robot.end_of_arm.gripper.task_control
    while True:
        robot.pull_status()
        task_control.set_velocity(linear=(0.05, 0, 0))  # Forward, in the direction the gripper points
        robot.push_command()
    ```

    Poses are 4x4 matrices in one of these frames:
        'base': base_footprint, on the floor under the robot's center. Points from `robot.sensors` are in this frame.
        'odom': the base's odometry. It stays where it is when the robot moves.
        'gripper': `tool_frame`, where it is now.

    `tool_frame` defaults to the tool attachment site, or with use_tool_attachment_site=False, to the grasp center of the
    robot's tool.
    """

    def __init__(
        self,
        robot: Robot | RobotClient,
        commands: FlyingGripperCommands | None = None,
        kinematics: ToolFrameKinematics | None = None,
        use_tool_attachment_site: bool = True,
    ):
        """
        Args:
            robot: The robot to move. It is not started or stopped.
            commands: How to command the joints. Defaults to the 'default' motion profile.
            kinematics: The kinematic model, to share one that is already loaded. Defaults to the model with the
                robot's tool.
            use_tool_attachment_site: Whether to move where the tool is mounted on the wrist, which is the same for
                every tool. If False, the grasp center of the robot's tool is moved, such as the point between the
                fingertips of a gripper. A tool without a grasp center, such as the tablet or none, raises ValueError.
        """
        self.robot = robot
        self.logger = getattr(robot, "logger", None) or logging.getLogger(__name__)
        self.commands = commands or FlyingGripperCommands.for_motion_profile("default")
        self.kinematics = kinematics or self._load_kinematics()
        self.velocity_controller = FlyingGripperVelocityController(self.kinematics)
        self.use_tool_attachment_site = use_tool_attachment_site

    @property
    def use_tool_attachment_site(self) -> bool:
        """Whether `tool_frame` defaults to the tool attachment site (True) or to the tool's grasp center (False)."""
        return self._use_tool_attachment_site

    @use_tool_attachment_site.setter
    def use_tool_attachment_site(self, value: bool) -> None:
        if not value:
            robot_tool = getattr(self.robot, "eoa_name", None)
            model_tool = getattr(self.kinematics, "tool_name", None)
            if robot_tool and model_tool and robot_tool != model_tool:
                raise ValueError(f"The kinematic model has the tool {model_tool!r}, not the robot's {robot_tool!r}, so it "
                                 "does not know where the robot's grasp center is. Use use_tool_attachment_site=True.")
            if not self.kinematics.model.existFrame(GRASP_CENTER_FRAME):
                raise ValueError(f"The tool {model_tool or robot_tool!r} has no grasp center ({GRASP_CENTER_FRAME}). "
                                 "Use use_tool_attachment_site=True.")
        self._use_tool_attachment_site = bool(value)

    @property
    def tool_frame(self) -> str:
        """The link that is moved when no `tool_frame` is given: FLYING_GRIPPER_FRAME or GRASP_CENTER_FRAME."""
        return FLYING_GRIPPER_FRAME if self.use_tool_attachment_site else GRASP_CENTER_FRAME

    def set_motion_profile(self, motion_profile: str) -> None:
        """Uses the speed limits and accelerations of 'slow', 'default', 'fast' or 'max' in the robot's parameters."""
        self.commands = FlyingGripperCommands.for_motion_profile(motion_profile)

    # ############# Where the gripper is #################

    def get_joint_positions(self) -> StretchJointPositions:
        """The joint positions in the robot's latest status, with the base's odometry."""
        wrist = self.robot.end_of_arm.status
        return StretchJointPositions(
            base_x=self.robot.base.status["x"],
            base_y=self.robot.base.status["y"],
            base_theta=self.robot.base.status["theta"],
            lift=self.robot.lift.status["pos"],
            arm=self.robot.arm.status["pos"],
            wrist_yaw=wrist["wrist_yaw"]["pos"],
            wrist_pitch=wrist["wrist_pitch"]["pos"],
            wrist_roll=wrist["wrist_roll"]["pos"],
        )

    def get_pose(
        self,
        frame: str = "base",
        tool_frame: str | None = None,
        joint_positions: StretchJointPositions | None = None,
    ) -> np.ndarray:
        """
        The pose of the gripper, as a 4x4 matrix.

        Args:
            frame: 'base' or 'odom'.
            tool_frame: The link to get the pose of. Defaults to `self.tool_frame`.
            joint_positions: The joints to compute it for, such as those that belong to a camera image. Defaults to
                the robot's latest status.
        """
        q = joint_positions or self.get_joint_positions()
        tool_frame = self._check_tool_frame(tool_frame)
        return np.linalg.inv(self._frame_in_odom(q, frame, tool_frame)) @ self._tool_in_odom(q, tool_frame)

    # ############# Motion #################

    def set_velocity(
        self,
        linear: Sequence[float] = (0.0, 0.0, 0.0),
        angular: Sequence[float] = (0.0, 0.0, 0.0),
        frame: str = "gripper",
        tool_frame: str | None = None,
        allow_base_translation: bool = True,
    ) -> StretchJointVelocities:
        """
        Queues commands that move the gripper at this velocity. Without `angular`, it keeps its orientation.

        All joints are slowed down equally if one would be faster than the motion profile allows, so the gripper keeps
        its direction. Near the limits of the arm and the wrist's yaw joint, the base takes over, by driving around the
        wrist if it has to turn the gripper. The gripper stops if joint limits leave it no way to move in about that
        direction.

        Args:
            linear: Velocity forward, left and up, in m/s.
            angular: Rotation around the forward, left and up axes, in rad/s.
            frame: The axes to move along. 'gripper': those of `tool_frame`. 'level': the direction the gripper points
                in, but level with the floor. 'base': those of the robot's base.
            tool_frame: The link that moves at this velocity, and that `angular` rotates around. Defaults to
                `self.tool_frame`.
            allow_base_translation: Whether the base may drive. If False, it only rotates, and does not take over from
                the arm or the wrist.

        Returns:
            The velocities that were queued.
        """
        q = self.get_joint_positions()
        tool_frame = self._check_tool_frame(tool_frame)
        tool_rotation = self._tool_in_odom(q, tool_frame)[:3, :3]
        axes = self._velocity_axes(q, frame, tool_rotation)
        to_tool = tool_rotation.T @ axes
        twist = np.concatenate([to_tool @ np.asarray(linear, dtype=float), to_tool @ np.asarray(angular, dtype=float)])
        self._update_limits()
        velocities = self.velocity_controller.update(
            dt=1 / CONTROL_RATE_HZ,
            current_pos=q,
            current_vel=None,
            target_vel=twist,
            target_frame=tool_frame,
            allow_base_translation=allow_base_translation,
        )
        self._send(velocities)
        return velocities

    def move_base(self, vx: float, vy: float) -> StretchJointVelocities:
        """
        Queues commands that drive the base while the gripper holds still.

        The gripper holds the pose, and the base keeps the directions, from the first of consecutive calls. The base
        may rotate. Everything stops when a joint reaches its limit.

        Args:
            vx: Velocity forward, in m/s.
            vy: Velocity to the left, in m/s.

        Returns:
            The velocities that were queued.
        """
        self._update_limits()
        velocities = self.velocity_controller.update_base(self.get_joint_positions(), np.array([vx, vy], dtype=float))
        self._send(velocities)
        return velocities

    def release_hold(self) -> None:
        """Makes the next move_base() hold the pose that the gripper has then."""
        self.velocity_controller.reset()

    def teleop_velocities(self, linear: Sequence[float], turn: float = 0.0) -> tuple[StretchJointVelocities, float]:
        """
        The joint velocities for gamepad teleop. They are not commanded, since teleop adds its own wrist motion.

        Unlike set_velocity(), this does not correct for the wrist yaw, which holds the heading while the base rotates,
        also shifting the gripper a little. A person steering does not notice.

        Args:
            linear: Velocity of the gripper forward, left and up, in m/s in its own frame.
            turn: How much the person wants to turn the gripper, from -1 (right) to 1 (left). The base does this near
                the limits of the wrist's yaw joint, by driving around the wrist.

        Returns:
            The joint velocities, and how much of `turn` is left for teleop to do with the wrist, from 0 to 1.
        """
        self._update_limits()
        twist = np.concatenate([np.asarray(linear, dtype=float), np.zeros(3)])
        q = self.get_joint_positions()
        controller = self.velocity_controller
        velocities = controller.scale_to_velocity_limits(self.kinematics.differential_ik(q, FLYING_GRIPPER_FRAME, twist))
        velocities = controller.extend_yaw(q, velocities)

        wrist_share = controller.get_wrist_yaw_share(q, turn)
        if wrist_share < 1:
            base_turn = controller.get_base_yaw_velocity(q, turn * (1 - wrist_share))
            velocities = StretchJointVelocities.from_numpy(velocities.to_numpy() + base_turn.to_numpy())
        return controller.scale_to_velocity_limits(velocities), wrist_share

    def send_body_velocities(self, velocities: StretchJointVelocities) -> None:
        """Queues commands for the base, lift and arm, and ignores the wrist's velocities."""
        v = velocities
        _, accel_xy, _, accel_w = self.commands.base._get_motion_params(is_rotating=abs(v.base_theta) >= 0.1)
        self.commands.base._move(v.base_x, v.base_y, v.base_theta, accel_xy, accel_w, self.robot)
        self.commands.lift._move(v.lift, self.robot)
        self.commands.arm._move(v.arm, self.robot)

    def stop(self) -> None:
        """Queues commands that stop the gripper."""
        self.release_hold()
        self.commands.base.stop_motion(self.robot)
        self.commands.lift.stop_motion(self.robot)
        self.commands.arm.stop_motion(self.robot)
        for joint in WRIST_JOINTS:
            getattr(self.commands, joint).stop_motion(self.robot)

    def move_to_pose(
        self,
        xyz: Sequence[float] | None = None,
        rpy: Sequence[float] | None = None,
        quat: Sequence[float] | None = None,
        frame: str = "base",
        tool_frame: str | None = None,
        linear_speed: float = 0.15,
        angular_speed: float = 1.0,
        position_tolerance: float = 0.01,
        rotation_tolerance: float = np.radians(3.0),
        timeout: float = 20.0,
        allow_base_translation: bool = True,
    ) -> bool:
        """
        Moves the gripper to a pose in a straight line, and waits until it is there.

        It pulls the robot's status and pushes commands itself. The robot is stopped when this returns or raises. There
        is no planning around obstacles, only the robot's own collision checks.

        Args:
            xyz: The position, in meters. None keeps the current position.
            rpy: The orientation, as roll, pitch and yaw in radians. In the 'base' frame, all zeros points the tool
                forward and level.
            quat: The orientation, as a quaternion x, y, z, w. With neither `rpy` nor `quat`, the gripper keeps its
                current orientation.
            frame: The frame of the pose: 'base', 'odom' or 'gripper'. 'base' and 'gripper' are where they are when the
                motion starts.
            tool_frame: The link to move to the pose. Defaults to `self.tool_frame`.
            linear_speed: The highest speed of the gripper, in m/s.
            angular_speed: The highest rotation speed of the gripper, in rad/s.
            position_tolerance: How close the position has to be, in meters.
            rotation_tolerance: How close the orientation has to be, in radians.
            timeout: How long to try, in seconds.
            allow_base_translation: Whether the base may drive. If False, it only rotates, and does not take over from
                the arm or the wrist.

        Returns:
            True if the gripper reached the pose. The reason is logged if it did not.
        """
        tool_frame = self._check_tool_frame(tool_frame)
        if xyz is None and rpy is None and quat is None:
            raise ValueError("Give at least one of xyz, rpy and quat.")
        if rpy is not None and quat is not None:
            raise ValueError("Give only one of rpy and quat.")

        self.robot.pull_status()
        if not self.robot.is_homed():
            self.logger.error("Cannot move the gripper: the robot is not homed.")
            return False

        q = self.get_joint_positions()
        target = self._tool_in_odom(q, tool_frame)
        frame_in_odom = self._frame_in_odom(q, frame, tool_frame)
        if xyz is not None:
            target[:3, 3] = (frame_in_odom @ np.append(np.asarray(xyz, dtype=float), 1.0))[:3]
        if rpy is not None or quat is not None:
            rotation = Rotation.from_euler("xyz", rpy) if rpy is not None else Rotation.from_quat(quat)
            target[:3, :3] = frame_in_odom[:3, :3] @ rotation.as_matrix()

        controller = FlyingGripperTrackingController(
            self.velocity_controller,
            translation_tolerance=position_tolerance,
            rotation_tolerance=rotation_tolerance,
            max_linear_speed=linear_speed,
            max_angular_speed=angular_speed,
            linear_deceleration=POSE_DECELERATION_M_S2,
            angular_deceleration=POSE_DECELERATION_RAD_S2,
        )
        controller.set_gains(POSE_GAIN)
        target_quat = Rotation.from_matrix(target[:3, :3]).as_quat()
        self._update_limits()

        start = last_progress = time.monotonic()
        first_error = best_error = None
        try:
            while True:
                cycle_start = time.monotonic()
                if self.robot.power_periph.status["runstop_event"]:
                    self.logger.error("Stopped moving the gripper: the robot is runstopped.")
                    return False

                q = self.get_joint_positions()
                velocities, state = controller.update(
                    dt=1 / CONTROL_RATE_HZ,
                    current_pos=q,
                    current_vel=None,
                    target_xyz=target[:3, 3],
                    target_quat=target_quat,
                    target_frame=tool_frame,
                    allow_base_translation=allow_base_translation,
                )
                if state == FlyingGripperTrackingState.FINISH:
                    return True

                error = np.array([controller.translation_error, controller.rotation_error])
                if first_error is None:
                    first_error = best_error = error
                is_closer = error < best_error - (0.001, np.radians(0.5))
                if np.any(is_closer):
                    last_progress = cycle_start
                    best_error = np.where(is_closer, error, best_error)
                reason = None
                if np.any(error > first_error + (MAX_RETREAT_M, MAX_RETREAT_RAD)):
                    reason = "it moved away from the pose"
                elif cycle_start - last_progress > NO_PROGRESS_S:
                    at_limit = ", ".join(self.velocity_controller.get_joints_at_limit(q))
                    reason = "it stopped getting closer" + (f" (at a limit: {at_limit})" if at_limit else "")
                elif cycle_start - start > timeout:
                    reason = f"it took longer than {timeout:g} s"
                if reason is not None:
                    self.logger.error(f"The gripper did not reach the pose: {reason}. It is still {error[0] * 1000:.0f} mm "
                                      f"and {np.degrees(error[1]):.0f} degrees away.")
                    return False

                self._send(velocities)
                self.robot.push_command()
                time.sleep(max(0.0, 1 / CONTROL_RATE_HZ - (time.monotonic() - cycle_start)))
                self.robot.pull_status()
        finally:
            self.stop()
            self.robot.push_command()

    # ############# Helpers #################

    def _load_kinematics(self) -> ToolFrameKinematics:
        """The model with the robot's tool, or the default tool's if stretch4_urdf has no model of it."""
        tool_name = getattr(self.robot, "eoa_name", None)
        if tool_name:
            try:
                return ToolFrameKinematics(tool_name=tool_name)
            except Exception as e:
                self.logger.warning(f"There is no kinematic model with the tool {tool_name!r}, so its grasp center is "
                                    f"unknown. The tool attachment site still works. ({e})")
        return ToolFrameKinematics()

    def _check_tool_frame(self, tool_frame: str | None) -> str:
        """The link to use: `tool_frame`, or `self.tool_frame` if it is None. Raises ValueError if there is none."""
        tool_frame = tool_frame or self.tool_frame
        if not self.kinematics.model.existFrame(tool_frame):
            raise ValueError(f"The robot's model has no link {tool_frame!r}.")
        return tool_frame

    def _tool_in_odom(self, q: StretchJointPositions, tool_frame: str) -> np.ndarray:
        return np.array(self.kinematics.forward(q, tool_frame).homogeneous)  # forward() returns a view into its model

    def _frame_in_odom(self, q: StretchJointPositions, frame: str, tool_frame: str) -> np.ndarray:
        if frame == "odom":
            return np.eye(4)
        if frame == "base":
            pose = np.eye(4)
            pose[:3, :3] = _rotation_z(q.base_theta)
            pose[:2, 3] = q.base_x, q.base_y
            return pose
        if frame == "gripper":
            return self._tool_in_odom(q, tool_frame)
        raise ValueError(f"Unknown frame {frame!r}. Use 'base', 'odom' or 'gripper'.")

    @staticmethod
    def _velocity_axes(q: StretchJointPositions, frame: str, tool_rotation: np.ndarray) -> np.ndarray:
        if frame == "gripper":
            return tool_rotation
        if frame == "base":
            return _rotation_z(q.base_theta)
        if frame == "level":
            return _rotation_z(np.arctan2(tool_rotation[1, 0], tool_rotation[0, 0]))
        raise ValueError(f"Unknown frame {frame!r}. Use 'gripper', 'level' or 'base'.")

    def _update_limits(self) -> None:
        """Gives the controller the limits of the motion profile, and the position limits that the robot reports."""
        lower, upper = {}, {}
        statuses = {"lift": self.robot.lift.status, "arm": self.robot.arm.status}
        statuses.update({joint: self.robot.end_of_arm.status[joint] for joint in WRIST_JOINTS})
        for joint, status in statuses.items():
            low, high = status.get("soft_motion_limits") or (None, None)
            if low is not None and high is not None:
                lower[joint], upper[joint] = low, high
        self.velocity_controller.set_joint_limits(
            velocity=self.commands.velocity_limits(), acceleration=self.commands.accelerations())
        self.velocity_controller.set_position_limits(lower, upper)

    def _send(self, velocities: StretchJointVelocities) -> None:
        """Queues commands for all joints."""
        self.send_body_velocities(velocities)
        for joint in WRIST_JOINTS:
            velocity, command = getattr(velocities, joint), getattr(self.commands, joint)
            if velocity != 0:
                command._move(
                    np.degrees(velocity * WRIST_LOOKAHEAD_S), self.robot, velocity=abs(velocity), hold_on_stop=True)
            else:
                command.stop_motion(self.robot)


def _rotation_z(angle: float) -> np.ndarray:
    return Rotation.from_euler("z", angle).as_matrix()
