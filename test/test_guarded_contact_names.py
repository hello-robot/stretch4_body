#!/usr/bin/env python3
"""The deprecated guarded contact sensitivity names keep working: no hardware needed."""
from unittest.mock import MagicMock

import pytest

from stretch4_body.core.gamepad_enums import GuardedContactSensitivity
from stretch4_body.core.guarded_contact_names import resolve_guarded_contact_name, STRENGTH_LEVELS
from stretch4_body.core.prismatic_joint import PrismaticJoint
from stretch4_body.core.guarded_contact import GuardedContact
from stretch4_body.core.robot_params import RobotParams
from stretch4_body.robot.robot import Robot
from stretch4_body.robot.robot_client import OmniBaseClient, RobotClient
from stretch4_body.subsystem.end_of_arm.wrist_pitch import WristPitch
from stretch4_body.subsystem.omnibase import OmniBase

SUBSYSTEMS = ('lift', 'arm', 'omnibase', 'end_of_arm')
ROBOT_NAMES = {  # name -> what lift, arm, omnibase and end_of_arm are set to
    None: ('medium_strength',) * 4,
    'default': ('medium_strength',) * 4,
    'high_sensitivity_manipulation': ('very_low_strength',) * 4,  # The old high sensitivity: firmware coefficient 0.0
    'strong_manipulation': ('high_strength',) * 4,  # Every joint takes the same level (no robot profiles)
}
JOINT_NAMES = {None: 0.5, 'sensitivity_default': 0.5, 'sensitivity_high': 0.0, 'sensitivity_low': 1.0}


def make_robot(cls):
    """A Robot or RobotClient with mocked subsystems, without connecting to anything."""
    r = cls.__new__(cls)
    r.robot_params = RobotParams.get_params()[1]
    r.params = r.robot_params['robot']
    r.logger = MagicMock()
    r.subsystems = {s: MagicMock() for s in SUBSYSTEMS}
    return r


@pytest.mark.parametrize('cls', [Robot, RobotClient])
@pytest.mark.parametrize('name', ROBOT_NAMES)
def test_robot_accepts_deprecated_names(cls, name):
    r = make_robot(cls)
    r.set_guarded_contact_sensitivity(name)
    r.logger.error.assert_not_called()
    for s, expected in zip(SUBSYSTEMS, ROBOT_NAMES[name]):
        r.subsystems[s].set_guarded_contact_sensitivity.assert_called_once_with(expected)


@pytest.mark.parametrize('cls', [Robot, RobotClient])
def test_robot_still_rejects_unknown_names(cls):
    r = make_robot(cls)
    r.set_guarded_contact_sensitivity('bogus')
    r.logger.error.assert_called_once()
    r.subsystems['arm'].set_guarded_contact_sensitivity.assert_not_called()


def test_modes_list_includes_deprecated_names():
    """stretch4_ros2 checks its 'sensitivity' parameter against this list."""
    modes = make_robot(RobotClient).get_guarded_contact_modes()
    assert {'off', 'low_strength', 'medium_strength', 'high_strength'} <= set(modes)
    assert {n for n in ROBOT_NAMES if n} <= set(modes)
    assert len(modes) == len(set(modes))
    base_modes = make_robot(OmniBaseClient).get_guarded_contact_modes()
    assert {n for n in JOINT_NAMES if n} <= set(base_modes)


@pytest.mark.parametrize('name', JOINT_NAMES)
def test_stepper_joints_accept_deprecated_names(name):
    params = RobotParams.get_params()[1]['hello-motor-arm']
    joint = PrismaticJoint.__new__(PrismaticJoint)
    joint.logger = MagicMock()
    joint.motor = MagicMock(hw_valid=False, params=params, status={'in_guarded_event': 0})
    joint.guarded_contact = GuardedContact('arm', [joint.motor], {}, joint.logger)
    joint.set_guarded_contact_sensitivity(name)
    joint.motor.set_guarded_contact_sensitivity.assert_called_once_with(JOINT_NAMES[name], JOINT_NAMES[name])

    base = OmniBase.__new__(OmniBase)
    base.logger = MagicMock()
    base.wheels = [MagicMock(hw_valid=False, params=params, status={'in_guarded_event': 0})]
    base.guarded_contact = GuardedContact('omnibase', base.wheels, {}, base.logger)
    base.set_guarded_contact_sensitivity(name)
    base.wheels[0].set_guarded_contact_sensitivity.assert_called_once_with(JOINT_NAMES[name], JOINT_NAMES[name])


def test_wrist_accepts_deprecated_names():
    wrist = WristPitch()
    for old, new in (('sensitivity_high', 'very_low_strength'), ('sensitivity_low', 'high_strength'),
                     ('sensitivity_default', 'medium_strength')):
        wrist.set_guarded_contact_sensitivity(old)
        assert wrist.status['guarded_contact']['sensitivity'] == new


def test_only_deprecated_names_warn():
    logger = MagicMock()
    for name in (None, 'off', 'low_strength', 'medium_strength', 'high_strength'):
        resolve_guarded_contact_name(name, logger)
    logger.warning.assert_not_called()
    resolve_guarded_contact_name('default', logger)
    logger.warning.assert_called_once()


def test_gamepad_enum_deprecated_members():
    G = GuardedContactSensitivity
    assert G.HIGH_SENSITIVITY_MANIPULATION is G.very_low_strength
    assert G.MEDIUM is G.medium_strength
    assert G.STRONG_MANIPULATION is G.high_strength


def test_deprecated_level_keys_in_yaml_still_apply():
    from stretch4_body.core.guarded_contact_names import migrate_deprecated_param_names
    user = {'hello-motor-lift': {'guarded_contact': {'sensitivity_default': {'coeff_sensitivity_pos': 0.7},
                                                     'sensitivity_low': {'coeff_sensitivity_neg': 0.9},
                                                     'high_strength': {'coeff_sensitivity_neg': 0.8}}},
            'robot': {'guarded_contact': {'strong_manipulation': {'lift': 'sensitivity_low'}}},
            'eoa_tool': {'devices': {'wrist_yaw': {'guarded_contact': {'sensitivity_high': {'contact_mA_pos': 80.0}}}}}}
    renamed = migrate_deprecated_param_names(user, 'stretch_user_params.yaml')
    assert len(renamed) == 4
    lift = user['hello-motor-lift']['guarded_contact']
    assert lift == {'medium_strength': {'coeff_sensitivity_pos': 0.7}, 'high_strength': {'coeff_sensitivity_neg': 0.8}}  # Current name wins
    assert user['robot']['guarded_contact'] == {'high_strength': {'lift': 'sensitivity_low'}}
    assert user['eoa_tool']['devices']['wrist_yaw']['guarded_contact'] == {'very_low_strength': {'contact_mA_pos': 80.0}}


def test_every_old_robot_profile_name_still_works():
    from stretch4_body.core.gamepad_enums import GuardedContactSensitivity as G
    for old in ('default', 'high_sensitivity_manipulation', 'strong_manipulation', 'high_sensitivity_nav'):
        assert resolve_guarded_contact_name(old) in STRENGTH_LEVELS
    for member in ('MEDIUM', 'HIGH_SENSITIVITY_MANIPULATION', 'STRONG_MANIPULATION', 'HIGH_SENSITIVITY_NAV'):
        assert getattr(G, member).get_name() in STRENGTH_LEVELS
