"""
Names of the guarded contact sensitivities, and the DEPRECATED names they replaced.

New code should use 'low_strength', 'medium_strength', 'high_strength' or 'off'. The old names are only
accepted so that other repos (eg the stretch4_ros2 'sensitivity' parameter) and user code keep working.
"""

DEFAULT_GUARDED_CONTACT_SENSITIVITY = 'medium_strength'

# BACKWARD COMPATIBILITY: deprecated name -> current name. Do not add new names here.
DEPRECATED_ROBOT_SENSITIVITY_NAMES = {  # Robot-level profiles
    'default': 'medium_strength',
    'high_sensitivity_manipulation': 'low_strength',
    'strong_manipulation': 'high_strength',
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
