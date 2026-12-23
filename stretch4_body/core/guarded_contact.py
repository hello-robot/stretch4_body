"""
Guarded contact for a stepper joint (lift, arm) or the base: one on/off switch, one strength level, and
the models that detect a contact.

Models:
  model_0  The stepper firmware's current thresholds, one set per strength level in the motor params
           (hello-motor-<joint>: guarded_contact). Always runs, with or without stretch_body_server.
  model_1  A calibrated model of the motor current (core/guarded_contact_model.ModelGuardedContact), run in
           software. Added by listing it after model_0 in the joint's guarded_contact.models. It runs only under
           stretch_body_server, which steps it every control cycle (SentryGuardedContactModel).
  model_2  As model_1, for the telescoping arm: its model also tracks which link is sliding
           (core/guarded_contact_model.LinkModelGuardedContact).
  The wrist joints have no current-reporting firmware, so they use ServoGuardedContact instead
  (subsystem/end_of_arm/servo_guarded_contact.py), with the same names, levels and status keys.

Strength levels ('very_low_strength', 'low_strength', 'medium_strength', 'high_strength', or 'off') are the API, the
same for every joint: each model has params mapping each level to its own thresholds. very_low_strength stops on the
least force. The deprecated sensitivity names are still accepted, see guarded_contact_names.py.

While a software model is running, model_0 is the backstop: it is set to BACKSTOP_LEVEL, as the software model
is the more sensitive one. Otherwise model_0 uses the level that was set.
"""
from stretch4_body.core.guarded_contact_names import (resolve_guarded_contact_name, DEFAULT_GUARDED_CONTACT_SENSITIVITY,
                                                      STRENGTH_LEVELS, GUARDED_CONTACT_MODES, missing_levels)

BACKSTOP_LEVEL = 'high_strength'


def software_model_classes():
    """Software guarded contact models, by the name used in the guarded_contact.models param."""
    from stretch4_body.core.guarded_contact_model import ModelGuardedContact, LinkModelGuardedContact
    return {c.name: c for c in (ModelGuardedContact, LinkModelGuardedContact)}


class GuardedContact:
    """
    name: joint name, for messages and model files
    motors: the joint's Steppers (one, or the three base wheels)
    params: the joint's guarded_contact params ({} for model_0 alone)
    can_enable: False to refuse turning it on (eg the base's enable_guarded_mode param is 0)
    """
    def __init__(self, name, motors, params=None, logger=None, can_enable=True):
        self.name = name
        self.motors = list(motors)
        self.params = params or {}
        self.logger = logger
        self.can_enable = can_enable
        models = list(self.params.get('models', ['model_0']) or [])
        if 'model_0' not in models:
            self._log('warning', f"{name}: guarded_contact.models leaves out model_0. The firmware's guarded contact runs anyway.")
        self.software_models = [m for m in models if m != 'model_0']  # Run only under stretch_body_server
        self.enabled = False
        self.level = DEFAULT_GUARDED_CONTACT_SENSITIVITY
        self.default_level = self._default_level()
        self.firmware_level = self.level
        self.software = {}  # The software models that loaded, by name
        self.software_running = False
        gc0 = self.motors[0].params['guarded_contact']
        for motor in self.motors:
            missing = missing_levels(motor.params['guarded_contact'])
            if missing:
                self._log('error', f"{name}: {motor.name} guarded_contact params have no {', '.join(missing)}")
        self.coeff_pos = gc0[self.level]['coeff_sensitivity_pos']
        self.coeff_neg = gc0[self.level]['coeff_sensitivity_neg']
        self.status = {}
        self.update_status()

    # ---- levels and the switch ---------------------------------------------------------------------

    def _default_level(self):
        """The level to start at: the default_strength param ('off', a level, or a deprecated name), else medium_strength."""
        name = resolve_guarded_contact_name(self.params.get('default_strength'), self.logger)
        if name not in GUARDED_CONTACT_MODES:
            self._log('warning', f"{self.name}: unknown guarded_contact.default_strength {name}, using {DEFAULT_GUARDED_CONTACT_SENSITIVITY}")
            return DEFAULT_GUARDED_CONTACT_SENSITIVITY
        return name

    def get_levels(self):
        """The strength levels, weakest first."""
        return list(STRENGTH_LEVELS)

    def get_modes(self):
        """The names set_sensitivity() takes."""
        return ['off'] + self.get_levels()

    def set_sensitivity(self, name):
        """
        Select a strength level, which also turns guarded contact on, or 'off' to turn it off.
        None means medium_strength. Returns False, changing nothing, for an unknown name.
        """
        name = resolve_guarded_contact_name(name, self.logger)
        if name == 'off':
            self.disable()
            return True
        if name not in self.get_levels():
            self._log('error', f'{self.name}: unknown guarded contact sensitivity {name}, keeping {self.level}')
            return False
        self.level = name
        return self.enable()

    def enable(self):
        """Turn guarded contact on at the present level. Returns False if it may not be turned on."""
        if not self.can_enable:
            self._log('warning', f'{self.name}: guarded contact is disabled by its enable_guarded_mode param. Not turning it on.')
            return False
        self.enabled = True
        self._apply()
        return True

    def disable(self):
        """Turn guarded contact off, for every model. Clears any software model contact."""
        self.enabled = False
        for m in self.software.values():
            m.reset()
        self._apply()

    # ---- software models ---------------------------------------------------------------------------

    def load_software_models(self, calibration_dir=None):
        """Load the software models listed in the params. Returns the names of those that loaded."""
        classes = software_model_classes()
        for name in self.software_models:
            cls = classes.get(name)
            if cls is None:
                self._log('error', f'{self.name}: unknown guarded contact model {name} in guarded_contact.models')
                continue
            m = cls(self.name, self.params.get(name, {}), self.logger)
            if not m.set_level(self.level):
                self._log('error', f'{self.name}: guarded contact {name} params have no {self.level} level. Not running it.')
                continue
            if m.load(calibration_dir):
                self.software[name] = m
        not_running = [n for n in self.software_models if n not in self.software]
        if not_running:
            self._log('warning', f"{self.name}: guarded contact {', '.join(not_running)} not running (see above). "
                                 f"Using model_0 (the firmware's guarded contact) at the set level only.")
        return list(self.software)

    def set_software_running(self, running):
        """
        Called by whatever steps the software models: True while it does, False while it is paused.
        model_0 moves between its own level and the backstop to match.
        """
        running = bool(running) and bool(self.software)
        if running != self.software_running:
            self.software_running = running
            for m in self.software.values():
                m.reset()  # The joint may have moved unwatched
            self._apply()

    def step_software(self, motor, pos, vel):
        """Step the software models. Returns the name of a model that detected a contact this cycle, or None."""
        tripped = None
        if self.software_running:
            for name, m in self.software.items():
                if m.step(self.enabled, motor, pos, vel) and tripped is None:
                    tripped = name
        self.update_status()
        return tripped

    def clear_software_events(self):
        """End the software models' contacts (the joint has a new motion command), so they watch the next motion."""
        for m in self.software.values():
            m.clear_event()
        self.update_status()

    # ---- model_0 -----------------------------------------------------------------------------------

    def _apply(self):
        """Push the switch and level to model_0 (as firmware commands) and to the software models."""
        level = BACKSTOP_LEVEL if self.software_running else self.level
        self.firmware_level = level
        for i, motor in enumerate(self.motors):
            if not self.enabled:
                motor.disable_guarded_mode()
                continue
            motor.enable_guarded_mode()
            lv = motor.params['guarded_contact'][level]
            p, n = lv['coeff_sensitivity_pos'], lv['coeff_sensitivity_neg']
            motor.set_guarded_contact_sensitivity(p, n)
            if i == 0:
                self.coeff_pos, self.coeff_neg = p, n
        for m in self.software.values():
            m.set_level(self.level)
        self.update_status()

    # ---- status ------------------------------------------------------------------------------------

    def update_status(self):
        firmware_event = any(bool(m.status.get('in_guarded_event')) for m in self.motors)
        software_events = [n for n, m in self.software.items() if m.in_event]
        source = 'model_0' if firmware_event else (software_events[0] if software_events else None)
        self.status.update({
            'enabled': self.enabled,
            'sensitivity': self.level,
            'models': ['model_0'] + (list(self.software) if self.software_running else []),
            'in_guarded_event': source is not None,
            'source': source,
            'model_0': {'level': self.firmware_level, 'coeff_sensitivity_pos': self.coeff_pos,
                        'coeff_sensitivity_neg': self.coeff_neg, 'in_guarded_event': firmware_event},
        })
        for n, m in self.software.items():
            self.status[n] = m.get_status()
        return self.status

    def _log(self, level, msg):
        if self.logger is not None:
            getattr(self.logger, level)(msg)
