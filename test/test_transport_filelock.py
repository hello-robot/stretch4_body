#!/usr/bin/env python3
"""
A board's transport lock is released when it fails to start, e.g. while it is off USB.

No hardware needed: the port never exists, and the locks are kept in a temporary folder.
"""
import os
from unittest import mock

import pytest

import stretch4_body.core.hello_utils as hello_utils
from stretch4_body.core.transport.transport import Transport
from stretch4_body.utils.file_access_utils import is_locked

DEVICE = 'hello-motor-lift'
MISSING_PORT = '/dev/hello-test-port-that-does-not-exist'


@pytest.fixture
def lock_path(tmp_path):
    """
    Keep the transport locks in a temporary folder, and release any a test left held.

    Args:
        tmp_path: Pytest's temporary folder.

    Returns:
        The path of DEVICE's lock file.
    """
    with mock.patch.object(hello_utils, 'build_transport_file_lock_path',
                           side_effect=lambda d: str(tmp_path / 'locks' / f'{d}.txt')):
        yield hello_utils.build_transport_file_lock_path(DEVICE)
        hello_utils.free_transport_filelock(DEVICE)


def missing_transport():
    """
    A transport named after DEVICE whose port does not exist.

    Returns:
        The Transport.
    """
    t = Transport(f'/dev/{DEVICE}')
    t.port_name = MISSING_PORT  # device_name stays DEVICE: the lock is named after it
    return t


def test_missing_port_releases_the_lock(lock_path):
    """A transport whose port can't be opened fails to start and leaves its lock free."""
    assert not os.path.exists(MISSING_PORT)
    t = missing_transport()
    assert not t.startup()
    assert not is_locked(lock_path)
    # Another process, e.g. the server, can take it
    assert hello_utils.acquire_transport_filelock(DEVICE)


def test_exception_while_opening_releases_the_lock(lock_path):
    """A transport that raises while opening its port leaves its lock free, and the error is raised."""
    t = missing_transport()
    with mock.patch('stretch4_body.core.transport.transport.TransportPySerial.startup',
                    side_effect=RuntimeError('boom')):
        with pytest.raises(RuntimeError):
            t.startup()
    assert not is_locked(lock_path)


def test_stop_keeps_a_lock_it_does_not_hold(lock_path):
    """Stopping a transport that couldn't take its lock doesn't release the lock's holder."""
    assert hello_utils.acquire_transport_filelock(DEVICE)
    t = missing_transport()
    assert not t.startup()
    t.stop()
    assert is_locked(lock_path)


def test_stepper_off_usb_releases_the_lock(lock_path):
    """A stepper started while its board is off USB, as before a firmware flash, leaves its lock free."""
    from stretch4_body.core.stepper import Stepper
    motor = Stepper(f'/dev/{DEVICE}')
    motor.transport.port_name = MISSING_PORT
    assert not motor.startup()
    motor.stop()
    assert not is_locked(lock_path)


def test_stepper_error_after_opening_releases_the_lock(lock_path):
    """A stepper whose board opens but fails to answer closes its port and leaves its lock free."""
    from stretch4_body.core.stepper import Stepper
    motor = Stepper(f'/dev/{DEVICE}')
    with mock.patch.object(motor.transport, 'startup', side_effect=lambda: motor.transport._take_filelock()), \
            mock.patch.object(motor.transport, 'do_rpc', side_effect=KeyError('firmware_version')):
        assert not motor.startup()
    assert not is_locked(lock_path)


def test_power_periph_error_after_opening_releases_the_lock(tmp_path):
    """A power board that opens but fails to answer closes its port and leaves its lock free."""
    from stretch4_body.subsystem.power_periph import PowerPeriph
    with mock.patch.object(hello_utils, 'build_transport_file_lock_path',
                           side_effect=lambda d: str(tmp_path / 'locks' / f'{d}.txt')):
        pimu = PowerPeriph()
        device = pimu.transport.device_name
        try:
            with mock.patch.object(pimu.transport, 'startup', side_effect=lambda: pimu.transport._take_filelock()), \
                    mock.patch.object(pimu.transport, 'do_rpc', side_effect=RuntimeError('no reply')):
                assert not pimu.startup()
            assert not is_locked(hello_utils.build_transport_file_lock_path(device))
        finally:
            hello_utils.free_transport_filelock(device)
