from mesonpy import *
import shutil
import os

_orig_which = shutil.which

def _patched_which(cmd, mode=os.F_OK | os.X_OK, path=None):
    if cmd in ('ninja', 'meson'):
        # Return just the command name so meson-python doesn't hardcode the ephemeral pip-build-env path
        return cmd
    return _orig_which(cmd, mode, path)

shutil.which = _patched_which

import glob
import re

def _use_tool_names_in_build_ninja(config_settings=None):
    # Meson writes the full path of the meson and ninja it ran with into build.ninja.
    # Under pip's build isolation that is /tmp/pip-build-env-*/..., which is gone
    # after a reboot, so the rebuild-on-import of an editable install then fails.
    # Use the command names instead, as the editable loader already does.
    names = {}
    for name in ('meson', 'ninja'):
        path = _orig_which(name)
        if path:
            names[path] = names[os.path.realpath(path)] = name
    if not names:
        return
    tool_path = re.compile(r'(?<![^\s=])(%s)(?=\s|$)' % '|'.join(re.escape(p) for p in names))
    build_dirs = glob.glob(os.path.join('build', '*'))
    configured = (config_settings or {}).get('build-dir') or (config_settings or {}).get('builddir')
    if isinstance(configured, str):
        build_dirs.append(configured)
    for build_dir in build_dirs:
        build_ninja = os.path.join(build_dir, 'build.ninja')
        if not os.path.isfile(build_ninja):
            continue
        with open(build_ninja, encoding='utf-8') as f:
            text = f.read()
        fixed = tool_path.sub(lambda m: names[m.group(1)], text)
        if fixed != text:
            with open(build_ninja, 'w', encoding='utf-8') as f:
                f.write(fixed)

import mesonpy
if hasattr(mesonpy, 'build_editable'):
    def build_editable(wheel_directory, config_settings=None, metadata_directory=None):
        os.environ['IS_EDITABLE_INSTALL'] = '1'
        try:
            return mesonpy.build_editable(wheel_directory, config_settings, metadata_directory)
        finally:
            _use_tool_names_in_build_ninja(config_settings)

if hasattr(mesonpy, 'get_requires_for_build_editable'):
    def get_requires_for_build_editable(config_settings=None):
        os.environ['IS_EDITABLE_INSTALL'] = '1'
        return mesonpy.get_requires_for_build_editable(config_settings)

if hasattr(mesonpy, 'prepare_metadata_for_build_editable'):
    def prepare_metadata_for_build_editable(metadata_directory, config_settings=None):
        os.environ['IS_EDITABLE_INSTALL'] = '1'
        try:
            return mesonpy.prepare_metadata_for_build_editable(metadata_directory, config_settings)
        finally:
            _use_tool_names_in_build_ninja(config_settings)
