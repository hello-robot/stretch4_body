from stretch4_body.behavior.sentries.sentry import Sentry


class SentryGuardedContactModel(Sentry):
    """
    Runs the software guarded contact models (eg model_1) of the joints, under stretch_body_server.

    The models live in the joints (core/guarded_contact.py). A software model needs to be stepped every
    control cycle, at the rate it was calibrated for, on the latest status. This sentry does that: the
    SentryManager steps it at the control loop rate, right after pull_status().

    At startup each joint that lists software models (after model_0) in its guarded_contact.models params loads them.
    While this sentry is paused (eg during a routine) the models do not run, and the joints' firmware
    guarded contact (model_0) returns from its backstop level to the level that was set.

    Without stretch_body_server nothing steps the software models, so only model_0 runs.
    """
    def __init__(self, robot):
        Sentry.__init__(self, name="sentry_guarded_contact_model", robot=robot)
        self.joints = []
        self.status = {}

    def startup(self):
        if not Sentry.startup(self):
            return False
        for name, subsystem in self.robot.subsystems.items():
            if hasattr(subsystem, 'start_software_guarded_contact') and subsystem.start_software_guarded_contact():
                self.joints.append(subsystem)
                self.status[name] = subsystem.status['guarded_contact']
        if self.joints:
            self.logger.info(f"SentryGuardedContactModel: running software guarded contact for {', '.join(j.name for j in self.joints)}")
        return True

    def step(self):
        for joint in self.joints:
            joint.step_software_guarded_contact()

    def pause(self):
        for joint in self.joints:
            joint.pause_software_guarded_contact()

    def unpause(self):
        for joint in self.joints:
            joint.resume_software_guarded_contact()
