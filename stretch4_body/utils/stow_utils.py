import math


def get_stow_errors(robot, lift_tol=0.01, arm_tol=0.025, eoa_tol=0.1, joints=None):
    """Returns {joint: None if it is at its stow position, else a description} for the joints present in a RobotCore or RobotClient, or only those in joints."""
    cfg = robot.robot_params[robot.params['tool']]['stow']
    errors = {}
    for joint, stow_pos in cfg.items():
        if joints is not None and joint not in joints:
            continue
        if joint in ('lift', 'arm'):
            if joint not in robot.subsystems:
                continue
            pos = robot.status[joint]['pos']
            calibrated = robot.status[joint].get('motor', {}).get('pos_calibrated', True)
            tol = lift_tol if joint == 'lift' else arm_tol
            err = pos - stow_pos
        else:
            eoa_status = robot.status.get('end_of_arm', {})
            if joint not in eoa_status:
                continue
            pos = eoa_status[joint]['pos']
            calibrated = eoa_status[joint].get('pos_calibrated', True)
            tol = eoa_tol
            # Wrap, since wrist angles may be reported as +/-pi
            err = math.remainder(pos - stow_pos, 2 * math.pi)
        errors[joint] = None
        if abs(err) > tol:
            errors[joint] = f'{joint} at {pos:.3f}, expected {stow_pos}' + ('' if calibrated else ' (not homed)')
    return errors


def describe_unstowed_joints(robot):
    """
    Returns a description of each joint that is not at its stow position, and whether it is not homed. """
    return ', '.join(e for e in get_stow_errors(robot).values() if e)
