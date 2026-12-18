#!/usr/bin/env python3
"""
Hardware-free tests for the flying gripper, on a simulated robot with acceleration limits and delayed commands.
"""
from unittest.mock import MagicMock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from stretch4_body.core import flying_gripper as fg
from stretch4_body.core.gamepad_control_mappings import ControlMapping
from stretch4_kinematics.controllers.flying_gripper_velocity_controller import REACTION_TIME_S
from stretch4_kinematics.kinematic_models import ToolFrameKinematics

STEP_S = 0.005
DELAY_STEPS = 8  # Commands take effect, and status is as old as, 40 ms
WATCHDOG_S = 1.0
LIMITS = {"lift": (0.0, 1.1), "arm": (0.0, 0.5), "wrist_yaw": (-1.13, 4.27), "wrist_pitch": (-1.11, 4.25), "wrist_roll": (-1.11, 4.25)}


@pytest.fixture(scope="module")
def kinematics():
    return ToolFrameKinematics()


class SimRobot:
    """Stands in for RobotClient. Time only passes in sleep()."""

    def __init__(self, **joints):
        self.now = 0.0
        self.q = {"x": 0.0, "y": 0.0, "theta": 0.0, "lift": 0.7, "arm": 0.2, "wrist_yaw": 0.0, "wrist_pitch": 0.0, "wrist_roll": 0.0} | joints
        self.v = dict.fromkeys(self.q, 0.0)
        self.velocity_commands = {}  # name: (time, velocity, acceleration)
        self.position_commands = {}  # name: (target, velocity)
        self.queue = {}
        self.in_flight = []
        self.runstop = False
        self.homed = True
        self.roll_sign = 1
        self.pushes = 0
        self.history = []
        self.errors = []
        self.logger = MagicMock()
        self.logger.error = self.errors.append
        self.base, self.lift, self.arm, self.end_of_arm, self.power_periph = (_Part() for _ in range(5))
        self.base.set_velocity = lambda x, y, w, a_m=None, a_r=None: self.queue.update(
            x=("velocity", x, a_m or 0.25), y=("velocity", y, a_m or 0.25), theta=("velocity", w, a_r or 2.0))
        self.lift.set_velocity = lambda v, a_m=None: self.queue.update(lift=("velocity", v, a_m or 0.3))
        self.arm.set_velocity = lambda v, a_m=None: self.queue.update(arm=("velocity", v, a_m or 0.4))
        self.end_of_arm.move_by = lambda joint, x, v=None, a=None: self.queue.update({joint: ("move_by", x, v)})
        self.end_of_arm.hold_position = lambda joint: self.queue.update({joint: ("move_by", 0.0, 1.0)})
        self.pull_status()

    def is_homed(self):
        return self.homed

    def pull_status(self):
        q = self.history[-DELAY_STEPS] if len(self.history) >= DELAY_STEPS else self.q
        self.base.status = {"x": q["x"], "y": q["y"], "theta": q["theta"]}
        self.lift.status, self.arm.status = ({"pos": q[j], "soft_motion_limits": LIMITS[j]} for j in ("lift", "arm"))
        self.end_of_arm.status = {j: {"pos": q[j], "soft_motion_limits": LIMITS[j]} for j in fg.WRIST_JOINTS}
        self.power_periph.status = {"runstop_event": self.runstop}

    def push_command(self):
        self.pushes += 1
        self.in_flight.append((self.now + DELAY_STEPS * STEP_S, self.queue))
        self.queue = {}

    def sleep(self, seconds):
        for _ in range(max(1, round(seconds / STEP_S))):
            self._step()

    def _step(self):
        self.now += STEP_S
        while self.in_flight and self.in_flight[0][0] <= self.now:
            for name, (kind, value, limit) in self.in_flight.pop(0)[1].items():
                if kind == "velocity":
                    self.velocity_commands[name] = (self.now, value, limit)
                else:
                    sign = self.roll_sign if name == "wrist_roll" else 1
                    self.position_commands[name] = (self.q[name] + sign * value, limit)
        body = {}
        for name, (commanded_at, velocity, acceleration) in self.velocity_commands.items():
            if self.now - commanded_at > WATCHDOG_S:
                velocity = 0.0
            self.v[name] += np.clip(velocity - self.v[name], -acceleration * STEP_S, acceleration * STEP_S)
            body[name] = self.v[name] * STEP_S
        c, s = np.cos(self.q["theta"]), np.sin(self.q["theta"])
        dx, dy = body.pop("x", 0.0), body.pop("y", 0.0)
        body["x"], body["y"] = c * dx - s * dy, s * dx + c * dy
        for name, (target, velocity) in self.position_commands.items():
            body[name] = np.clip(target - self.q[name], -velocity * STEP_S, velocity * STEP_S)
        for name, change in body.items():
            self.q[name] = float(np.clip(self.q[name] + change, *LIMITS.get(name, (-np.inf, np.inf))))
        self.history.append(dict(self.q))


class _Part:
    pass


@pytest.fixture
def make(monkeypatch, kinematics):
    def make_robot(**joints):
        robot = SimRobot(**joints)
        monkeypatch.setattr(fg.time, "monotonic", lambda: robot.now)
        monkeypatch.setattr(fg.time, "sleep", robot.sleep)
        return robot, fg.FlyingGripper(robot, kinematics=kinematics)
    return make_robot


def true_pose(robot, gripper, frame="odom", **kwargs):
    """Where the gripper really is, without the status delay."""
    robot.sleep(1.0)
    robot.pull_status()
    return gripper.get_pose(frame, **kwargs)


def angle_between(a, b):
    return np.linalg.norm(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).as_rotvec())


@pytest.mark.parametrize("profile", ["slow", "default", "max"])
@pytest.mark.parametrize("xyz, rpy", [
    ((0.1, 0, 0), None),
    ((0, 0.1, 0), None),
    ((0, -0.1, 0.15), None),
    ((0, 0, 0), (0, 0, 0.6)),      # These only rotate, which stretch4_kinematics' tracking controller ignores
    ((0, 0, 0), (0, -0.6, 0)),
    ((0, 0, 0), (0.6, 0, 0)),
    ((0.15, -0.1, 0.1), (0.2, 0.4, 0.5)),
    ((1.0, 0.3, 0), None),         # Out of the arm's reach, so the base has to drive
])
def test_reaches_pose_relative_to_the_gripper(make, profile, xyz, rpy):
    robot, gripper = make(theta=2.5, wrist_yaw=0.3, wrist_roll=0.2)
    gripper.set_motion_profile(profile)
    target = gripper.get_pose("odom")
    relative = np.eye(4)
    relative[:3, 3] = xyz
    relative[:3, :3] = Rotation.from_euler("xyz", rpy or (0, 0, 0)).as_matrix()
    target = target @ relative

    assert gripper.move_to_pose(xyz=xyz, rpy=rpy, frame="gripper")
    reached = true_pose(robot, gripper)
    assert np.linalg.norm(reached[:3, 3] - target[:3, 3]) < 0.015
    assert np.degrees(angle_between(reached, target)) < 5


def test_reaches_pose_in_the_base_frame_where_the_base_was(make):
    robot, gripper = make(x=3.0, y=-2.0, theta=2.0)
    base = np.eye(4)
    base[:3, :3] = Rotation.from_euler("z", 2.0).as_matrix()
    base[:2, 3] = 3.0, -2.0
    assert gripper.move_to_pose(xyz=(1.1, 0.2, 0.8), rpy=(0, np.pi / 2, 0), tool_frame="grasp_center_link", timeout=30)
    in_old_base = np.linalg.inv(base) @ true_pose(robot, gripper, tool_frame="grasp_center_link")
    np.testing.assert_allclose(in_old_base[:3, 3], (1.1, 0.2, 0.8), atol=0.015)
    np.testing.assert_allclose(in_old_base[:3, 0], (0, 0, -1), atol=0.07)  # Points down


def test_moves_in_a_straight_line_without_rotating(make):
    robot, gripper = make(wrist_yaw=0.6)
    start = gripper.get_pose("odom")
    assert gripper.move_to_pose(xyz=(0, 0.3, 0), frame="gripper")
    for q in robot.history[::10]:
        robot.history = [q]
        robot.q = q
        robot.pull_status()
        offset = np.linalg.inv(start) @ gripper.get_pose("odom")
        assert np.linalg.norm(offset[[0, 2], 3]) < 0.02
        assert np.degrees(angle_between(np.eye(4), offset)) < 5


def test_base_does_not_drive_if_not_allowed(make):
    robot, gripper = make()
    assert gripper.move_to_pose(xyz=(0.15, 0.1, 0.1), frame="gripper", allow_base_translation=False)
    assert np.hypot(robot.q["x"], robot.q["y"]) < 0.002
    assert not gripper.move_to_pose(xyz=(1.0, 0, 0), frame="gripper", allow_base_translation=False)
    assert np.hypot(robot.q["x"], robot.q["y"]) < 0.002


def test_gives_up_on_an_unreachable_pose_and_says_why(make):
    robot, gripper = make()
    assert not gripper.move_to_pose(xyz=(0, 0, 0.6), frame="gripper")
    assert "at a limit: lift" in robot.errors[0]
    assert robot.now < 10
    robot.sleep(0.5)
    assert all(abs(v) < 1e-6 for v in robot.v.values())


def test_does_not_give_up_on_slow_motion(make):
    robot, gripper = make()
    assert gripper.move_to_pose(xyz=(0, 0, 0.08), frame="gripper", linear_speed=0.01)
    assert gripper.move_to_pose(rpy=(0, 0, 0.3), frame="gripper", angular_speed=0.05)


@pytest.mark.parametrize("wrist_yaw, turn", [(-0.9, -1.0), (4.1, 1.0)])
def test_base_takes_over_turning_at_the_wrist_yaw_limit(make, wrist_yaw, turn):
    robot, gripper = make(wrist_yaw=wrist_yaw, theta=0.5)
    start = gripper.get_pose("odom")
    assert gripper.move_to_pose(rpy=(0, 0, turn), frame="gripper")
    assert abs(robot.q["theta"] - 0.5) > 0.5
    low, high = LIMITS["wrist_yaw"]
    assert all(low < q["wrist_yaw"] < high for q in robot.history)
    end = true_pose(robot, gripper)
    assert np.linalg.norm(end[:3, 3] - start[:3, 3]) < 0.015
    assert np.degrees(angle_between(start, end)) == pytest.approx(np.degrees(abs(turn)), abs=5)


def test_base_does_not_take_over_turning_if_it_may_not_drive(make):
    robot, gripper = make(wrist_yaw=-0.9)
    assert not gripper.move_to_pose(rpy=(0, 0, -1.0), frame="gripper", allow_base_translation=False)
    assert "wrist_yaw" in robot.errors[0]
    assert np.hypot(robot.q["x"], robot.q["y"]) < 0.002


def test_stops_if_a_joint_moves_the_wrong_way(make):
    robot, gripper = make(wrist_roll=1.0)
    robot.roll_sign = -1
    start = robot.q["wrist_roll"]
    assert not gripper.move_to_pose(rpy=(0.5, 0, 0), frame="gripper")
    assert "moved away" in robot.errors[0]
    assert abs(robot.q["wrist_roll"] - start) < np.radians(45)


def test_stops_on_runstop_and_when_not_homed(make):
    robot, gripper = make()
    robot.runstop = True
    robot.pull_status()
    assert not gripper.move_to_pose(xyz=(0.1, 0, 0), frame="gripper")
    robot.homed = False
    pushes = robot.pushes
    assert not gripper.move_to_pose(xyz=(0.1, 0, 0), frame="gripper")
    assert robot.pushes == pushes


def test_stops_the_robot_when_interrupted(make, monkeypatch):
    robot, gripper = make()

    def sleep(seconds):
        robot.sleep(seconds)
        if robot.now > 1.0:
            raise KeyboardInterrupt

    monkeypatch.setattr(fg.time, "sleep", sleep)
    with pytest.raises(KeyboardInterrupt):
        gripper.move_to_pose(xyz=(0, 0.2, 0.2), frame="gripper")
    assert robot.in_flight[-1][1]["lift"][1] == 0
    robot.sleep(0.7)  # Before the watchdog would have stopped it
    assert all(abs(v) < 1e-6 for v in robot.v.values())


@pytest.mark.parametrize("frame, linear, expected", [
    ("gripper", (0.05, 0, 0), (0.05 * np.cos(0.5) * np.cos(0.4), 0.05 * np.sin(0.5) * np.cos(0.4), -0.05 * np.sin(0.4))),
    ("level", (0.05, 0, 0), (0.05 * np.cos(0.5), 0.05 * np.sin(0.5), 0)),
    ("base", (0, 0.05, 0.02), (0, 0.05, 0.02)),
])
@pytest.mark.parametrize("allow_base_translation", [True, False])
def test_velocity_frames(make, kinematics, frame, linear, expected, allow_base_translation):
    robot, gripper = make(theta=1.0, wrist_yaw=0.5, wrist_pitch=0.4, wrist_roll=0.3)
    v = gripper.set_velocity(linear, frame=frame, allow_base_translation=allow_base_translation)
    twist = kinematics.forward_velocity(gripper.get_joint_positions(), v, fg.FLYING_GRIPPER_FRAME)
    in_base = gripper.get_pose("base")[:3, :3] @ twist[:3]
    np.testing.assert_allclose(in_base, expected, atol=0.001)
    np.testing.assert_allclose(twist[3:], 0, atol=0.005)  # Keeps its orientation
    if not allow_base_translation:
        assert np.hypot(v.base_x, v.base_y) < 0.001


def test_stops_instead_of_swinging_when_the_arm_cannot_retract(make):
    robot, gripper = make(arm=0.0, wrist_yaw=0.5)
    v = gripper.set_velocity((-0.1, 0, 0), allow_base_translation=False).to_numpy()
    np.testing.assert_allclose(v, 0, atol=1e-6)
    v = gripper.set_velocity((-0.1, 0, 0)).to_numpy()  # Now the base drives instead
    assert v[0] < -0.05 and abs(v[4]) < 1e-6
    v = gripper.set_velocity((0, 0, 0.1), allow_base_translation=False)  # The arm being retracted blocks nothing else
    assert v.lift == pytest.approx(0.1, abs=0.002)


def test_does_not_swing_when_the_arm_reaches_its_limit(make):
    """Pulling a turned gripper straight back rotates the base, faster and faster as the arm gets shorter."""
    robot, gripper = make(arm=0.4, wrist_yaw=0.2, theta=0.3)
    gripper.set_motion_profile("fast")
    start = gripper.get_pose("odom")
    for _ in range(20):  # At the rate of a perception loop
        robot.pull_status()
        gripper.set_velocity((-0.45, 0, 0), frame="level", tool_frame="grasp_center_link", allow_base_translation=False)
        robot.push_command()
        robot.sleep(0.1)
    assert robot.q["arm"] < 0.03
    offset = np.linalg.inv(start) @ true_pose(robot, gripper)
    assert offset[0, 3] < -0.3
    assert abs(offset[1, 3]) < 0.07
    assert np.degrees(angle_between(np.eye(4), offset)) < 8


def test_never_drives_a_joint_past_its_limit(make):
    robot, gripper = make()
    rng = np.random.default_rng(0)
    names = ("lift", "arm", *fg.WRIST_JOINTS)
    for _ in range(500):
        for name in names:
            low, high = LIMITS[name]
            robot.q[name] = rng.choice([low, high, low + 0.01, high - 0.01, rng.uniform(low, high)])
        robot.pull_status()
        v = gripper.set_velocity(
            rng.uniform(-0.3, 0.3, 3), rng.uniform(-1, 1, 3) * rng.integers(2), allow_base_translation=bool(rng.integers(2)))
        assert np.all(np.isfinite(v.to_numpy()))
        assert np.all(np.abs(v.to_numpy()) <= gripper.commands.velocity_limits().to_numpy() + 1e-9)
        for name in names:
            low, high = LIMITS[name]
            ahead = robot.q[name] + getattr(v, name) * REACTION_TIME_S
            assert low - 1e-6 <= ahead <= high + 1e-6


def test_speed_limits_keep_the_direction(make, kinematics):
    robot, gripper = make(wrist_yaw=0.5)
    gripper.set_motion_profile("slow")
    v = gripper.set_velocity((0, 1.0, 1.0))
    assert np.max(np.abs(v.to_numpy()) / gripper.commands.velocity_limits().to_numpy()) == pytest.approx(1.0)
    linear = kinematics.forward_velocity(gripper.get_joint_positions(), v, fg.FLYING_GRIPPER_FRAME)[:3]
    np.testing.assert_allclose(linear / np.linalg.norm(linear), np.array([0, 1, 1]) / np.sqrt(2), atol=0.02)


def test_move_base_holds_the_gripper(make):
    robot, gripper = make(wrist_yaw=0.4)
    start = gripper.get_pose("odom")
    for _ in range(60):
        robot.pull_status()
        gripper.move_base(0.0, 0.08)
        robot.push_command()
        robot.sleep(1 / 30)
    assert robot.q["y"] > 0.1
    gripper.stop()
    robot.push_command()
    end = true_pose(robot, gripper)
    assert np.linalg.norm(end[:3, 3] - start[:3, 3]) < 0.03


class Teleop:
    """The parts of GamePadTeleop that the flying gripper mapping uses, on a simulated robot."""

    def __init__(self, robot, gripper):
        self.robot = robot
        self.flying_gripper = gripper
        self.use_devices = {"gripper": False}
        self.invert_pitch = False
        gripper.commands.base.motion_profile_angular = "slow"  # One lower than the others, like GamePadTeleop
        for joint in fg.WRIST_JOINTS:
            setattr(self, f"{joint}_command", getattr(gripper.commands, joint))
        for joint in ("base", "lift", "arm"):
            setattr(self, f"{joint}_command", getattr(gripper.commands, joint))

    def hold(self, seconds, **controller_state):
        """Holds these sticks and buttons for a while."""
        self.controller_state = {"right_trigger_pulled": 0.0} | controller_state
        for _ in range(round(seconds * 15)):
            self.robot.pull_status()
            ControlMapping.FLYING_GRIPPER_IK.do_motion(self.robot, self)
            self.robot.push_command()
            self.robot.sleep(1 / 15)


def heading(gripper):
    x_axis = gripper.get_pose("odom")[:3, 0]
    return np.arctan2(x_axis[1], x_axis[0])


@pytest.mark.parametrize("stick, wrist_yaw", [(1.0, -0.5), (-1.0, 3.6)])
def test_teleop_keeps_turning_past_the_wrist_yaw_limit(make, stick, wrist_yaw):
    robot, gripper = make(wrist_yaw=wrist_yaw)
    teleop = Teleop(robot, gripper)
    teleop.hold(3.0, right_stick_x=stick)
    start, base_start, position = heading(gripper), robot.q["theta"], gripper.get_pose("odom", "wrist_yaw_link")[:2, 3]
    teleop.hold(3.0, right_stick_x=stick)
    turned = (heading(gripper) - start + np.pi) % (2 * np.pi) - np.pi
    assert turned * -stick > 0.4
    assert robot.q["theta"] - base_start == pytest.approx(turned, abs=0.1)  # The base did all of it
    assert np.linalg.norm(gripper.get_pose("odom", "wrist_yaw_link")[:2, 3] - position) < 0.02  # Around the wrist
    assert np.hypot(robot.v["x"], robot.v["y"]) < 0.16

    teleop.hold(1.0)  # Letting go stops the base
    assert all(abs(v) < 1e-6 for v in robot.v.values())
    base = dict(robot.q)
    teleop.hold(0.5, right_stick_x=-stick)  # Turning back only needs the wrist
    assert (robot.q["wrist_yaw"] - base["wrist_yaw"]) * stick > 0.5
    assert np.hypot(robot.q["x"] - base["x"], robot.q["y"] - base["y"]) < 0.005


def test_teleop_does_not_move_the_base_to_turn_away_from_the_limits(make):
    robot, gripper = make(wrist_yaw=0.0)
    Teleop(robot, gripper).hold(0.3, right_stick_x=-1.0)
    assert robot.q["wrist_yaw"] > 0.5
    assert robot.q["x"] == robot.q["y"] == robot.q["theta"] == 0


def test_teleop_holds_the_heading_when_moving_sideways_at_the_wrist_yaw_limit(make):
    robot, gripper = make(wrist_yaw=-1.1)
    start = gripper.get_pose("odom")
    Teleop(robot, gripper).hold(2.0, left_stick_x=-1.0)  # To the left rotates the base left, and so the wrist right
    offset = np.linalg.inv(start) @ gripper.get_pose("odom")
    assert offset[1, 3] > 0.1
    assert np.degrees(angle_between(np.eye(4), offset)) < 3


def test_robot_stops_by_itself_when_commands_stop(make):
    robot, gripper = make()
    for _ in range(30):
        robot.pull_status()
        gripper.set_velocity((0.1, 0.1, 0.1), (0, 0, 0.5))
        robot.push_command()
        robot.sleep(1 / 30)
    robot.sleep(2.0)
    before = dict(robot.q)
    robot.sleep(1.0)
    assert robot.q == before


@pytest.mark.parametrize("kwargs", [
    {}, {"rpy": (0, 0, 0), "quat": (0, 0, 0, 1)}, {"xyz": (0, 0, 0), "frame": "map"}, {"xyz": (0, 0, 0), "tool_frame": "nose"}])
def test_rejects_bad_arguments(make, kwargs):
    robot, gripper = make()
    with pytest.raises(ValueError):
        gripper.move_to_pose(**kwargs)
    assert robot.pushes == 0


def test_tool_frame_sets_the_link_that_is_moved(make, kinematics):
    robot, gripper = make()
    assert gripper.tool_frame == fg.FLYING_GRIPPER_FRAME
    grasp_center = fg.FlyingGripper(robot, kinematics=kinematics, tool_frame=fg.GRASP_CENTER_FRAME)
    assert np.allclose(grasp_center.get_pose(), gripper.get_pose(tool_frame=fg.GRASP_CENTER_FRAME))
    assert not np.allclose(grasp_center.get_pose(), gripper.get_pose())

    target = grasp_center.get_pose("odom")
    target[:3, 3] += (0.1, 0.05, 0.05)
    assert grasp_center.move_to_pose(xyz=target[:3, 3], frame="odom")
    assert np.linalg.norm(true_pose(robot, grasp_center)[:3, 3] - target[:3, 3]) < 0.02


@pytest.mark.parametrize("tool", ["eoa_wrist_dw4_tool_pg4", "eoa_wrist_dw4_tool_nil", "user_tool_without_a_model"])
def test_loads_the_model_of_the_robots_tool(tool):
    robot = SimRobot()
    robot.eoa_name = tool
    gripper = fg.FlyingGripper(robot)
    if tool == "user_tool_without_a_model":
        assert gripper.kinematics.tool_name == "eoa_wrist_dw4_tool_sg4"  # Falls back to a model with the same wrist
    else:
        assert gripper.kinematics.tool_name == tool
    assert gripper.get_pose().shape == (4, 4)
    if tool == "eoa_wrist_dw4_tool_pg4":
        grasp_center = fg.FlyingGripper(robot, kinematics=gripper.kinematics, tool_frame=fg.GRASP_CENTER_FRAME)
        assert grasp_center.tool_frame == fg.GRASP_CENTER_FRAME
    else:  # A bare wrist has no grasp center, and the fallback model's would be another tool's
        with pytest.raises(ValueError, match="grasp"):
            fg.FlyingGripper(robot, kinematics=gripper.kinematics, tool_frame=fg.GRASP_CENTER_FRAME)


def test_end_of_arm_moves_the_attachment_site_and_the_gripper_its_grasp_center(monkeypatch):
    from stretch4_body.robot.robot_client import RobotClient
    robot = RobotClient()
    end_of_arm, gripper = robot.end_of_arm, robot.end_of_arm.gripper
    assert end_of_arm._task_control is None and gripper._task_control is None  # Not loaded until it is used
    assert end_of_arm.task_control.tool_frame == fg.FLYING_GRIPPER_FRAME
    assert gripper.task_control.tool_frame == fg.GRASP_CENTER_FRAME
    assert gripper.task_control.kinematics is end_of_arm.task_control.kinematics  # Loaded once
    assert end_of_arm.task_control.kinematics.tool_name == robot.eoa_name
    assert end_of_arm.task_control is end_of_arm.task_control and gripper.task_control is gripper.task_control
    assert end_of_arm.task_control.robot is robot and gripper.task_control.robot is robot

    calls = []
    monkeypatch.setattr(fg.FlyingGripper, "move_to_pose", lambda self, **kwargs: calls.append((self.tool_frame, kwargs)) or True)
    assert gripper.task_control.move_to_pose(xyz=[1, 0, 1], timeout=5)
    assert calls == [(fg.GRASP_CENTER_FRAME, {"xyz": [1, 0, 1], "timeout": 5})]
    assert not hasattr(gripper, "flying_gripper") and not hasattr(gripper, "move_gripper_to_pose")
    assert not hasattr(robot, "task_control")


def test_gripper_without_a_grasp_center_points_to_the_end_of_arm():
    from stretch4_body.robot.robot_client import RobotClient
    robot = RobotClient()
    robot.end_of_arm._task_control = fg.FlyingGripper(
        robot, kinematics=ToolFrameKinematics(tool_name="eoa_wrist_dw4_tool_nil"))
    with pytest.raises(ValueError, match="end_of_arm.task_control"):
        robot.end_of_arm.gripper.task_control


def test_task_control_without_a_robot_explains_why_it_cannot():
    from stretch4_body.robot.robot_client import EndOfArmClient, RobotClient
    robot = RobotClient()
    with pytest.raises(RuntimeError, match="RobotClient"):
        robot.end_of_arm.gripper.tool_metadata.client_class().task_control
    with pytest.raises(RuntimeError, match="RobotClient"):
        EndOfArmClient(name=robot.eoa_name).task_control
