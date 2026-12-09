"""An editable install must keep working after pip's temporary build
environment is gone, so the generated build.ninja may not point into it.

Runs without a robot and without meson-python: mesonpy is replaced by a
stand-in that writes the build.ninja lines Meson writes under pip.
"""
import importlib.util
import os
import sys
import types

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def ninja_text(meson, ninja):
    return '\n'.join([
        'rule SHSYM',
        ' command = %s --internal symbolextractor /src/build/cp312 $in $IMPLIB $out $CROSS' % meson,
        'rule REGENERATE_BUILD',
        ' command = %s --internal regenerate /src .' % meson,
        'build meson-internal__install: CUSTOM_COMMAND PHONY | all',
        ' COMMAND = %s install --no-rebuild' % meson,
        'build clean: CUSTOM_COMMAND PHONY',
        ' COMMAND = %s -t clean' % ninja,
        'build libtransport.so.p/transport.cpp.o: cpp_COMPILER ../../transport.cpp',
        ' ARGS = -I/opt/meson/include -I/opt/ninja',
        '',
    ])


@pytest.fixture
def backend(tmp_path, monkeypatch):
    """build_backend.py loaded in an empty source tree with a stand-in mesonpy."""
    written = {}

    def write_build_ninja(*args, **kwargs):
        for path, text in written.items():
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as f:
                f.write(text)
        return 'stand-in'

    fake = types.ModuleType('mesonpy')
    fake.build_editable = write_build_ninja
    fake.prepare_metadata_for_build_editable = write_build_ninja
    fake.get_requires_for_build_editable = lambda config_settings=None: []
    fake.__all__ = []
    monkeypatch.setitem(sys.modules, 'mesonpy', fake)
    monkeypatch.setattr('shutil.which', __import__('shutil').which)
    monkeypatch.delenv('IS_EDITABLE_INSTALL', raising=False)
    monkeypatch.chdir(tmp_path)

    # The temporary build environment pip puts first on PATH while it builds.
    build_env = tmp_path / 'pip-build-env-n1io5vg8' / 'overlay' / 'bin'
    build_env.mkdir(parents=True)
    for tool in ('meson', 'ninja'):
        (build_env / tool).write_text('#!/bin/sh\n')
        (build_env / tool).chmod(0o755)
    monkeypatch.setenv('PATH', str(build_env))

    spec = importlib.util.spec_from_file_location(
        'build_backend_under_test', os.path.join(REPO_ROOT, 'build_backend.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.written = written
    module.build_env = str(build_env)
    return module


def test_build_editable_leaves_no_build_env_path(backend, tmp_path):
    build_ninja = tmp_path / 'build' / 'cp312' / 'build.ninja'
    backend.written[str(build_ninja)] = ninja_text(backend.build_env + '/meson', backend.build_env + '/ninja')

    assert backend.build_editable(str(tmp_path / 'wheel')) == 'stand-in'

    text = build_ninja.read_text()
    assert 'pip-build-env' not in text
    assert text == ninja_text('meson', 'ninja')


def test_prepare_metadata_leaves_no_build_env_path(backend, tmp_path):
    build_ninja = tmp_path / 'build' / 'cp312' / 'build.ninja'
    backend.written[str(build_ninja)] = ninja_text(backend.build_env + '/meson', backend.build_env + '/ninja')

    backend.prepare_metadata_for_build_editable(str(tmp_path / 'meta'))

    assert 'pip-build-env' not in build_ninja.read_text()


def test_configured_build_dir_is_covered(backend, tmp_path):
    build_ninja = tmp_path / 'elsewhere' / 'build.ninja'
    backend.written[str(build_ninja)] = ninja_text(backend.build_env + '/meson', backend.build_env + '/ninja')

    backend.build_editable(str(tmp_path / 'wheel'), {'build-dir': str(tmp_path / 'elsewhere')})

    assert 'pip-build-env' not in build_ninja.read_text()


def test_other_paths_are_kept(backend, tmp_path):
    build_ninja = tmp_path / 'build' / 'cp312' / 'build.ninja'
    other = ninja_text('/opt/tools/meson', backend.build_env + '/ninja-build')
    backend.written[str(build_ninja)] = other

    backend.build_editable(str(tmp_path / 'wheel'))

    assert build_ninja.read_text() == other
