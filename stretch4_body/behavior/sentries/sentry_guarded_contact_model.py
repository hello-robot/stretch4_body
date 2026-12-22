from stretch4_body.behavior.sentries.sentry import Sentry
from stretch4_body.core.stepper import Stepper
import stretch4_body.core.guarded_contact_model as gcm


class GuardedContactMonitor:
    """
    Watches one prismatic joint. Compares its motor current to a model prediction, converts the error
    to an estimated contact force, and reports a contact once that force has been over the threshold
    for persistence_samples cycles.

    The threshold is: noise_margin * (model noise, as force) + extra_N
      model noise: the largest current error the calibration data sustained for persistence_samples, for the
                   present travel direction and distance travelled since the motion started (larger at the
                   start of a motion, where breakaway and controller transients are)
      extra_N: added force, eg from the sensitivity setting
    A motion starts each time checking begins (eg a new command, or a restart after a contact).

    drive: {'force_per_amp_N': motor force per amp with no losses (N/A), 'efficiency': drive efficiency (0-1]}
    fallback_noise_A: noise to use if the model has none (older model files)
    """
    def __init__(self, predictor, persistence_samples, drive, noise_margin=1.0, fallback_noise_A=0.0):
        self.predictor = predictor
        self.persistence_samples = persistence_samples
        self.drive = drive
        self.noise_margin = noise_margin
        self.fallback_noise_A = fallback_noise_A
        self.n_over = 0
        self.x_start = None
        self.signal_filter = gcm.SignalFilter(predictor.signal_filter_hz)
        self.status = {'in_guarded_event': False, 'guarded_events': 0, 'monitoring': False,
                       'current_predicted': 0.0, 'current_residual': 0.0, 'contact_force_N': 0.0,
                       'threshold_N': 0.0, 'threshold_A': 0.0, 'dist_since_start_m': 0.0, 'model_file': ''}

    def reset(self):
        self.predictor.reset()
        self.signal_filter.reset()
        self.n_over = 0
        self.x_start = None
        self.status['monitoring'] = False

    def noise_A(self, travel_dir, dist_since_start_m):
        if self.predictor.has_noise():
            return self.predictor.noise(travel_dir, dist_since_start_m)
        return self.fallback_noise_A

    def step(self, pos, vel, current, extra_N, check, ts=None):
        """
        Call every control cycle so the predictor tracks the joint.
        extra_N: force added to the noise threshold (N)
        check: False when the comparison should be skipped this cycle (not moving, guarded mode off, ...)
        ts: timestamp of the sample (s), for the signal filter when the model has one
        Returns True on the cycle a new contact is detected.
        """
        if ts is not None:
            current = self.signal_filter.step(current, ts)
        predicted = self.predictor.step(pos, vel)
        residual = current - predicted
        travel_dir = self.predictor.travel_direction()
        n_per_A = gcm.contact_force_per_amp(self.predictor.total_current(travel_dir), travel_dir,
                                            self.drive['force_per_amp_N'], self.drive['efficiency'])
        force = residual * n_per_A
        check = check and self.predictor.is_ready()
        if not check:
            self.x_start = None
        elif self.x_start is None:
            self.x_start = pos  # A new motion
        dist = 0.0 if self.x_start is None else abs(pos - self.x_start)
        threshold_N = self.noise_margin * self.noise_A(travel_dir, dist) * n_per_A + extra_N

        self.status['current_predicted'] = predicted
        self.status['current_residual'] = residual
        self.status['contact_force_N'] = force
        self.status['threshold_N'] = threshold_N
        self.status['threshold_A'] = threshold_N / n_per_A
        self.status['dist_since_start_m'] = dist
        self.status['monitoring'] = check
        if not check or abs(force) <= threshold_N:
            self.n_over = 0
            return False
        self.n_over += 1
        return self.n_over == self.persistence_samples


class SentryGuardedContactModel(Sentry):
    """
    Guarded contact for the prismatic joints, using a calibrated model of the expected motor current
    in place of the fixed current thresholds of the stepper firmware.

    For each joint in params['joints'] the most recent model in the calibration_guarded_contact
    directory is loaded at startup (see core/guarded_contact_model.py, made by REx_joint_sweep).
    A joint with no model is not monitored.

    The current error from prediction is converted to a contact force with the joint's drive calibration
    (params['drive'], see core/guarded_contact_model.contact_force_per_amp), so one sensitivity setting gives
    the same contact force in both directions. While a joint is executing a motion, a contact force over the
    threshold for persistence_samples cycles is a contact. The joint then goes limp (PrismaticJoint.enable_float:
    stiffness 0 in the same control mode, or safety mode on firmware before P9), and
    status[joint]['in_guarded_event'] is set until the next motion command for the joint arrives.

    Threshold: noise_margin * (largest error seen in calibration at this point of a motion) + sensitivity * sensitivity_span_N
      sensitivity 0.0: just above anything normal motion produced in calibration, so it should not trip without a contact
      sensitivity 1.0: sensitivity_span_N more force than that

    A joint is not monitored while its guarded mode is disabled, its runstop is on, or it is not homed.
    """
    MOTION_MODES = (Stepper.MODE_POS_TRAJ, Stepper.MODE_POS_TRAJ_INCR, Stepper.MODE_VEL_TRAJ,
                    Stepper.MODE_POS_TRAJ_WAYPOINT, Stepper.MODE_POS_PID, Stepper.MODE_VEL_PID)

    def __init__(self, robot):
        Sentry.__init__(self, name="sentry_guarded_contact_model", robot=robot)
        self.monitors = {}
        self.status = {}

    def startup(self):
        if not Sentry.startup(self):
            return False
        for joint_name in self.params['joints']:
            if self.robot.get_subsystem(joint_name) is None:
                continue
            try:
                predictor, path = gcm.load_latest_model(joint_name)
            except (ValueError, KeyError, OSError) as e:
                self.logger.warning(f'SentryGuardedContactModel: could not load model for {joint_name}: {e}')
                continue
            if predictor is None:
                self.logger.warning(f'SentryGuardedContactModel: no model for {joint_name} in {gcm.get_calibration_dir()}. '
                                    f'Not monitoring {joint_name}. Run REx_joint_sweep to make one.')
                continue
            if not predictor.has_noise():
                self.logger.warning(f'SentryGuardedContactModel: {path} has no noise calibration. Using {self.params["fallback_noise_A"]} A. '
                                    f'Make a new model with REx_joint_sweep --model_sweep and --fit_model.')
            elif predictor.model.get('persistence_samples', self.params['persistence_samples']) != self.params['persistence_samples']:
                self.logger.warning(f'SentryGuardedContactModel: {path} noise was calibrated for persistence_samples='
                                    f'{predictor.model["persistence_samples"]}, but it is {self.params["persistence_samples"]}.')
            monitor = GuardedContactMonitor(predictor, self.params['persistence_samples'], self.params['drive'][joint_name],
                                            self.params['noise_margin'], self.params['fallback_noise_A'])
            monitor.status['model_file'] = path
            self.monitors[joint_name] = monitor
            self.status[joint_name] = monitor.status
            self.logger.info(f'SentryGuardedContactModel: monitoring {joint_name} with {path} (on {predictor.current_signal})')
        return True

    def unpause(self):
        # The joints may have moved in ways the monitors did not see (eg homing)
        for monitor in self.monitors.values():
            monitor.reset()

    def get_sensitivity(self, joint_name):
        """params['sensitivity'] may be one number for all joints, a dict per joint, or None (0.5)."""
        s = self.params.get('sensitivity')
        if isinstance(s, dict):
            s = s.get(joint_name)
        return 0.5 if s is None else max(0.0, min(1.0, float(s)))

    def get_extra_force(self, joint_name, monitor, vel):
        extra = self.get_sensitivity(joint_name) * self.params['sensitivity_span_N']
        # The model is not calibrated above the fastest motion it was fit to. Loosen as speed goes past it.
        max_vel_fit = monitor.predictor.max_vel_fit
        if max_vel_fit is not None:
            extra += self.params['overspeed_thresh_N_per_mps'] * max(0.0, abs(vel) - max_vel_fit)
        return extra

    def step(self):
        for joint_name, monitor in self.monitors.items():
            joint = self.robot.subsystems[joint_name]
            motor = joint.motor
            ms = motor.status

            if (monitor.status['in_guarded_event'] and motor._command['mode'] != Stepper.MODE_SAFETY
                    and motor._command['stiffness'] > 0):
                monitor.status['in_guarded_event'] = False  # A new motion command has arrived

            check = (motor.hw_valid and bool(motor.gains['enable_guarded_mode']) and ms['pos_calibrated']
                     and not ms['runstop_on'] and not ms['in_guarded_event'] and not monitor.status['in_guarded_event']
                     and ms['mode'] in self.MOTION_MODES and ms['is_mg_moving'])

            vel = joint.status['vel']
            current = ms.get(monitor.predictor.current_signal, ms['current'])  # Same signal the model was fit on
            if monitor.step(joint.status['pos'], vel, current, self.get_extra_force(joint_name, monitor, vel), check,
                            ts=ms['timestamp']):
                monitor.status['in_guarded_event'] = True
                monitor.status['guarded_events'] += 1
                joint.enable_float()  # Go limp. A new motion command re-engages the joint
                self.logger.info(f"SentryGuardedContactModel: guarded contact on {joint_name} at {joint.status['pos']:.3f} m, "
                                 f"{monitor.status['dist_since_start_m']*1000:.1f} mm into the motion. "
                                 f"Estimated force {monitor.status['contact_force_N']:.1f} N (threshold {monitor.status['threshold_N']:.1f} N). "
                                 f"Current {current:.2f} A ({monitor.predictor.current_signal}), expected {monitor.status['current_predicted']:.2f} "
                                 f"+/- {monitor.status['threshold_A']:.2f} A")
