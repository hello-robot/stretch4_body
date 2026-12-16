"""Tests for `stretch_body_server --version`, which reports the installed and the running server's versions."""

import copy
import threading
import time

import pytest

from stretch4_body.core import client_server
from stretch4_body.robot.robot_server import RobotServer
from stretch4_body.tools import stretch_body_server as sbs
from stretch4_body.utils import version_info
from stretch4_body.utils.version_info import describe_version, get_version_info, is_same_version

INSTALLED = {'version': '2026.12.14', 'editable': True,
             'git': {'branch': 'main', 'commit': 'aaa111', 'commit_date': '2026-12-14 10:00:00 -0500'}}
OTHER_COMMIT = {'version': '2026.12.14', 'editable': True,
                'git': {'branch': 'feature', 'commit': 'bbb222', 'commit_date': '2026-12-01 10:00:00 -0500'}}
RELEASE = {'version': '2026.11.1', 'editable': False, 'git': None}


@pytest.fixture(autouse=True)
def isolated_server(monkeypatch, tmp_path):
    """Keeps these tests off the sockets of a server running on this machine, and fixes the installed version."""
    monkeypatch.setattr(client_server, 'is_user_in_group', lambda group: True)
    monkeypatch.setattr(version_info, 'is_user_in_group', lambda group: True)
    for port in ('PORT_ADMIN', 'PORT_COMMAND', 'PORT_STATUS'):
        monkeypatch.setattr(client_server, port, str(tmp_path / 'zmq' / port.lower()))
    monkeypatch.setattr(version_info, 'get_version_info', lambda: copy.deepcopy(INSTALLED))


@pytest.fixture
def serve():
    """Returns a function that runs a server on the isolated sockets, answering admin messages with the given callback."""
    stop = threading.Event()
    threads = []

    def start(cb_admin):
        server = client_server.StretchBodyServer()
        assert server.startup()

        def loop():
            while not stop.is_set():
                server.dispatch_admin_messages(cb_admin)
                time.sleep(0.005)
            server.stop()

        threads.append(threading.Thread(target=loop, daemon=True))
        threads[-1].start()

    yield start
    stop.set()
    for t in threads:
        t.join(timeout=5)


def robot_server(version_info):
    """A RobotServer that only knows its version, to answer admin messages with the real dispatch."""
    server = RobotServer.__new__(RobotServer)
    server.version_info = version_info
    server.logger = client_server.logging.getLogger('test')
    return server


def test_same_version(serve, capsys):
    serve(robot_server(INSTALLED)._cb_admin_dispatch)
    sbs.print_versions()
    installed, running = capsys.readouterr().out.split('Running server:')
    assert '2026.12.14' in installed and 'aaa111' in installed
    assert '2026.12.14' in running and 'aaa111' in running
    assert 'versions are the same' in running
    assert '--restart' not in running and 'different user' not in running


@pytest.mark.parametrize('running_info, expected', [(OTHER_COMMIT, 'bbb222'), (RELEASE, '2026.11.1')])
def test_different_version(serve, capsys, running_info, expected):
    serve(robot_server(running_info)._cb_admin_dispatch)
    sbs.print_versions()
    installed, running = capsys.readouterr().out.split('Running server:')
    assert 'aaa111' in installed and expected not in installed
    assert expected in running and 'aaa111' not in running
    assert 'versions are different' in running and '--restart' in running
    assert '--kill' not in running and 'different user' not in running


def test_server_without_version_query(serve, capsys):
    """A server that predates the query echoes it back."""
    serve(lambda message: None)
    sbs.print_versions()
    running = capsys.readouterr().out.split('Running server:')[1]
    assert 'Unknown' in running and "Can't tell" in running and '--restart' in running


@pytest.fixture
def owned_by_alice(monkeypatch):
    """Makes the running server look like another user's."""
    monkeypatch.setattr(client_server, 'is_file_owned_by_current_user', lambda path: False)
    monkeypatch.setattr(client_server, 'get_file_owner', lambda path: 'alice')


def test_different_version_of_other_user(serve, capsys, owned_by_alice):
    """--restart can't replace another user's server, so it has to be killed first."""
    serve(robot_server(OTHER_COMMIT)._cb_admin_dispatch)
    sbs.print_versions()
    out = capsys.readouterr().out
    assert 'different user (alice)' in out and 'versions are different' in out
    assert 0 < out.index('--kill') < out.index('--restart')


def test_same_version_of_other_user(serve, capsys, owned_by_alice):
    serve(robot_server(INSTALLED)._cb_admin_dispatch)
    sbs.print_versions()
    out = capsys.readouterr().out
    assert 'different user (alice)' in out and 'versions are the same' in out
    assert '--kill' not in out and '--restart' not in out


def test_no_server(capsys):
    sbs.print_versions()
    installed, running = capsys.readouterr().out.split('Running server:')
    assert 'aaa111' in installed
    assert 'No server is running' in running


def test_user_not_in_group(monkeypatch, capsys):
    """Being unable to connect isn't reported as no server running."""
    monkeypatch.setattr(version_info, 'is_user_in_group', lambda group: False)
    sbs.print_versions()
    running = capsys.readouterr().out.split('Running server:')[1]
    assert 'Unknown' in running and 'No server' not in running


def test_is_same_version():
    assert is_same_version(INSTALLED, INSTALLED) is True
    assert is_same_version(RELEASE, RELEASE) is True
    assert is_same_version(INSTALLED, OTHER_COMMIT) is False
    assert is_same_version(INSTALLED, RELEASE) is False
    # The commit is unreadable, e.g. git refuses to read another user's checkout
    assert is_same_version(INSTALLED, {**INSTALLED, 'git': None}) is None


def test_get_version_info():
    import stretch4_body
    info = get_version_info()
    assert info['version'] == stretch4_body.__version__
    assert info['git'] is None or info['editable']


def test_describe_version():
    assert describe_version(RELEASE) == '2026.11.1'
    assert describe_version(INSTALLED) == '2026.12.14 (editable install, main @ aaa111)'
    assert describe_version({**INSTALLED, 'git': None}) == '2026.12.14 (editable install)'
