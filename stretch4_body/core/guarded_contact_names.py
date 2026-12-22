"""
Names of the guarded contact sensitivities, and the DEPRECATED names they replaced.

New code should use 'very_low_strength', 'low_strength', 'medium_strength', 'high_strength' or 'off'. The old names
are only accepted so that other repos (eg the stretch4_ros2 'sensitivity' parameter) and user code keep working.
"""

DEFAULT_GUARDED_CONTACT_SENSITIVITY = 'medium_strength'

# The strength levels, from the one that stops on the least force. A model (or joint) that has no params for a level
# uses its next stronger level: eg the firmware (model_0) has nothing more sensitive than low_strength, so
# very_low_strength runs it at low_strength, while model_1 has a very_low_strength of its own.
STRENGTH_LEVELS = ['very_low_strength', 'low_strength', 'medium_strength', 'high_strength']


def level_with_fallback(name, present):
    """The level in present (names a model has params for) to use for name: name, else the next stronger one. None if none."""
    if name in present:
        return name
    if name in STRENGTH_LEVELS:
        for n in STRENGTH_LEVELS[STRENGTH_LEVELS.index(name) + 1:]:
            if n in present:
                return n
    return None


def available_levels(present):
    """The levels a model with params for present can run: those it has, and the weaker ones that fall back to them."""
    present = list(present)
    return ([n for n in STRENGTH_LEVELS if level_with_fallback(n, present) is not None]
            + [n for n in present if n not in STRENGTH_LEVELS])

# BACKWARD COMPATIBILITY: deprecated name -> current name. Do not add new names here.
DEPRECATED_ROBOT_SENSITIVITY_NAMES = {  # Robot-level profiles
    'default': 'medium_strength',
    'high_sensitivity_manipulation': 'low_strength',
    'strong_manipulation': 'high_strength',
    # Was the base at high sensitivity with the lift and arm at default. No profile matches; low_strength keeps the base
    # as it was and makes the lift and arm more sensitive, never less.
    'high_sensitivity_nav': 'low_strength',
}
DEPRECATED_JOINT_SENSITIVITY_NAMES = {  # Per-joint sensitivities. Note high sensitivity is low strength.
    'sensitivity_default': 'medium_strength',
    'sensitivity_high': 'low_strength',
    'sensitivity_low': 'high_strength',
}
_DEPRECATED_NAMES = {**DEPRECATED_ROBOT_SENSITIVITY_NAMES, **DEPRECATED_JOINT_SENSITIVITY_NAMES}


def resolve_guarded_contact_name(name, logger=None):
    """
    Get the current name for a guarded contact sensitivity, translating (and warning about) deprecated ones.
    None means the default. Names that are not deprecated are returned as they are, valid or not.
    """
    if not name:
        return DEFAULT_GUARDED_CONTACT_SENSITIVITY
    if name not in _DEPRECATED_NAMES:
        return name
    current = _DEPRECATED_NAMES[name]
    if logger is not None:
        logger.warning(f"Guarded contact sensitivity '{name}' is deprecated, use '{current}'")
    return current


def with_deprecated_names(names, deprecated_names):
    """List names followed by the deprecated names that are still accepted for them."""
    names = list(names)
    return names + [old for old, new in deprecated_names.items() if new in names and old not in names]


# BACKWARD COMPATIBILITY: the per-motion contact_sensitivity_pos/neg arguments (eg move_to(..., contact_sensitivity_pos=0.2))
# are named for sensitivity but act as strength: 0.0 stops at the least force. contact_strength_pos/neg replace them,
# with the same values. The old names are still accepted, with a warning.
_warned_sensitivity_args = set()


def resolve_contact_strength(strength_pos, strength_neg, sensitivity_pos=None, sensitivity_neg=None, logger=None, caller=''):
    """
    Get the (pos, neg) contact strength for one motion command from its contact_strength_* and deprecated
    contact_sensitivity_* arguments. The new names win if both are given. None means the joint's present level.
    """
    if sensitivity_pos is not None or sensitivity_neg is not None:
        if logger is not None and caller not in _warned_sensitivity_args:
            _warned_sensitivity_args.add(caller)
            logger.warning(f"{caller}: contact_sensitivity_pos/neg are deprecated, use contact_strength_pos/neg "
                           f"(same values: 0.0 stops at the least force)")
        strength_pos = sensitivity_pos if strength_pos is None else strength_pos
        strength_neg = sensitivity_neg if strength_neg is None else strength_neg
    return strength_pos, strength_neg


def unused_param_warnings(params, source=''):
    """Messages for guarded contact params in a YAML that are no longer read, saying what to use instead."""
    out = []
    old = params.get('sentry_guarded_contact_model', {})
    if isinstance(old, dict):
        instead = {
            'sensitivity': "the strength level a joint starts at is <joint>.guarded_contact.default_strength "
                           "(very_low_strength, low_strength, medium_strength or high_strength)",
            'drive': "the drive calibration is <joint>.guarded_contact.model_1.drive (REx_joint_sweep --calibrate_force writes it there)",
        }
        for k in old:
            if k != 'enabled':
                out.append(f"{source}: sentry_guarded_contact_model.{k} is no longer used: "
                           + instead.get(k, "model_1's settings are in <joint>.guarded_contact.model_1"))
    return out


def migrate_deprecated_param_names(params, source=''):
    """
    BACKWARD COMPATIBILITY: rename deprecated sensitivity keys in a params dict loaded from YAML (eg a level
    overridden in stretch_user_params.yaml as hello-motor-lift: guarded_contact: sensitivity_default: {...}),
    so the override still applies under the current name. A current key in the same file wins over a deprecated one.
    Looks at every guarded_contact dict, at any depth (joints, motors, end of arm devices and robot profiles).
    Changes params in place. Returns a description of each key renamed.
    """
    renamed = []

    def walk(d, path):
        for k, v in list(d.items()):
            if not isinstance(v, dict):
                continue
            if k == 'guarded_contact':
                for old, new in _DEPRECATED_NAMES.items():
                    if old not in v:
                        continue
                    old_v = v.pop(old)
                    if isinstance(old_v, dict) and isinstance(v.get(new), dict):
                        merged = dict(old_v)
                        merged.update(v[new])
                        v[new] = merged
                    elif new not in v:
                        v[new] = old_v
                    renamed.append(f"{source}: {'.'.join(path + [k, old])} -> {new}")
            walk(v, path + [k])

    walk(params, [])
    return renamed
