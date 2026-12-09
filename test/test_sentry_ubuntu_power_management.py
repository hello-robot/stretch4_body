import logging
import subprocess
from unittest import mock

import pytest

import stretch4_body.behavior.sentries.sentry_ubuntu_power_management as sentry_module
from stretch4_body.behavior.sentries.sentry_ubuntu_power_management import (
    SentryUbuntuPowerManagement,
    watcher_subprocess_step,
)


class ListHandler(logging.Handler):
    def __init__(self):
        super().__init__()
        self.log_records = []

    def emit(self, record):
        self.log_records.append(record)


class FakeRobot:
    subsystems = {}


TOOL_FAILURES = [
    pytest.param(FileNotFoundError(2, "No such file or directory", "powerprofilesctl"), id="not-installed"),
    pytest.param(subprocess.CalledProcessError(1, ["powerprofilesctl", "get"]), id="exits-non-zero"),
]


@pytest.fixture
def sentry():
    # No watcher process is spawned and nothing is run with sudo in these tests.
    with mock.patch.object(sentry_module, "Process") as process, \
         mock.patch.object(sentry_module, "set_power_profile", return_value=True) as set_power_profile:
        process.return_value.is_alive.return_value = False
        s = SentryUbuntuPowerManagement(FakeRobot())
        s.set_power_profile = set_power_profile
        handler = ListHandler()
        s.logger.addHandler(handler)
        s.log_records = handler.log_records
        yield s
        s.logger.removeHandler(handler)


@pytest.mark.parametrize("failure", TOOL_FAILURES)
def test_startup_survives_unusable_powerprofilesctl(sentry, failure):
    with mock.patch.object(sentry_module.subprocess, "check_output", side_effect=failure):
        assert sentry.startup() is True

    warnings = [r for r in sentry.log_records if r.levelno >= logging.WARNING]
    assert len(warnings) == 1
    assert warnings[0].levelno == logging.WARNING
    assert "powerprofilesctl" in warnings[0].getMessage()
    sentry.set_power_profile.assert_not_called()
    sentry.watcher_process.start.assert_not_called()


@pytest.mark.parametrize("failure", TOOL_FAILURES)
def test_unpause_after_unusable_powerprofilesctl_does_not_start_watcher(sentry, failure):
    with mock.patch.object(sentry_module.subprocess, "check_output", side_effect=failure):
        sentry.startup()
        # SentryManager.unpause() calls this, for example after a docking routine.
        sentry.unpause()

    sentry.watcher_process.start.assert_not_called()


@pytest.mark.parametrize("failure", TOOL_FAILURES)
def test_watcher_step_survives_unusable_powerprofilesctl(sentry, failure):
    status_out = {}
    with mock.patch.object(sentry_module.subprocess, "check_output", side_effect=failure):
        watcher_subprocess_step(sentry, None, status_out)

    assert status_out["last_known_mode"] is None
    assert [r for r in sentry.log_records if r.levelno >= logging.WARNING] == []
    sentry.set_power_profile.assert_not_called()


def test_startup_starts_watcher_when_powerprofilesctl_works(sentry):
    with mock.patch.object(sentry_module.subprocess, "check_output", return_value=sentry.power_profile + "\n"):
        assert sentry.startup() is True

    assert [r for r in sentry.log_records if r.levelno >= logging.WARNING] == []
    sentry.watcher_process.start.assert_called_once()
