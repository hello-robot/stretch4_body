"""Which stretch4_body this is: its version, and the git commit of an editable install."""
import json
import os
import subprocess
from dataclasses import dataclass
from importlib.metadata import distribution

import stretch4_body
from stretch4_body.core.client_server import StretchBodyClient, StretchBodyServer
from stretch4_body.utils.file_access_utils import is_user_in_group


def is_editable() -> bool:
    """True if stretch4_body is installed in editable mode, so it runs from a git checkout."""
    for name in ['hello-robot-stretch4-body', 'hello_robot_stretch4_body']:
        try:
            dist = distribution(name)
            direct_url_text = dist.read_text('direct_url.json')
            if direct_url_text:
                data = json.loads(direct_url_text)
                if data.get('dir_info', {}).get('editable', False):
                    return True
        except Exception:
            pass
    return False


def get_git_info() -> dict[str, str] | None:
    """The branch, commit and commit_date checked out where stretch4_body runs from, or None if it can't be read."""
    repo_dir = os.path.dirname(os.path.dirname(os.path.abspath(stretch4_body.__file__)))

    def git(*args: str) -> str:
        return subprocess.check_output(['git', *args], cwd=repo_dir, stderr=subprocess.DEVNULL).decode('utf-8').strip()

    try:
        return {'branch': git('rev-parse', '--abbrev-ref', 'HEAD'),
                'commit': git('rev-parse', 'HEAD'),
                'commit_date': git('log', '-1', '--format=%ci')}
    except Exception:
        return None


def get_version_info() -> dict:
    """
    Describe the stretch4_body this process imported.

    The git checkout can change under a running process, so a long-running process has to
    call this when it starts for the commit to be the one it is running.

    Returns:
        A JSON-serializable dict with 'version' (e.g. '2026.12.14'), 'editable', and 'git'
        (see get_git_info; None unless the install is editable).
    """
    editable = is_editable()
    return {'version': stretch4_body.__version__,
            'editable': editable,
            'git': get_git_info() if editable else None}


def is_same_version(a: dict, b: dict) -> bool | None:
    """
    Compare two get_version_info() dicts.

    Returns:
        True if they are the same version (and commit, for editable installs), False if they
        differ, or None if the versions match but an editable install's commit can't be compared.
    """
    if a['version'] != b['version']:
        return False
    if a['git'] and b['git']:
        return a['git']['commit'] == b['git']['commit']
    if a['editable'] or b['editable']:
        return None
    return True


def describe_version(info: dict) -> str:
    """One line for a get_version_info() dict, e.g. '2026.12.14 (editable install, main @ a8582b3416)'."""
    if not info['editable']:
        return info['version']
    git = info['git']
    return f"{info['version']} (editable install{', {} @ {}'.format(git['branch'], git['commit'][:10]) if git else ''})"


@dataclass
class VersionReport:
    """
    The installed stretch4_body against the one the running server uses. They differ if the
    install was updated since the server started, or if another user started it from their own.
    """
    installed: dict                 # get_version_info() of this process
    running: dict | None = None     # get_version_info() of the server, None if unknown or there is no server
    no_running_reason: str = ''     # Why running is None
    server_found: bool = False      # A server is running, even if it didn't report its version
    other_user: str | None = None   # Who started the server, if that isn't the current user

    @property
    def same(self) -> bool | None:
        """True or False if the versions are the same or different, None if that can't be told."""
        return None if self.running is None else is_same_version(self.installed, self.running)

    @property
    def running_text(self) -> str:
        """One line for the running server's version, or for why there isn't one."""
        return describe_version(self.running) if self.running else self.no_running_reason

    @property
    def verdict(self) -> str:
        """Whether the versions are the same. Empty if there is no server to compare with."""
        if not self.server_found:
            return ''
        if self.same is None:
            return "Can't tell if the running and installed versions are the same."
        if not self.same:
            return 'The running and installed versions are different.'
        # An editable install is compared by commit, which says nothing about edits on top of it
        caveat = ' (uncommitted changes are not compared)' if self.installed['editable'] else ''
        return f'The running and installed versions are the same{caveat}.'

    @property
    def other_user_text(self) -> str:
        """Says that another user started the server. Empty if the current user did."""
        if not self.other_user:
            return ''
        return f"The running server was started by a different user ({self.other_user}), from that user's install."

    @property
    def advice(self) -> str:
        """How to get the server onto the installed version. Empty if it already is, or there is no server."""
        if not self.server_found or self.same:
            return ''
        if self.other_user:
            # --restart refuses to replace another user's server
            return (f"To run your installed version, first stop {self.other_user}'s server with "
                    '`stretch_body_server --kill` (check with them first), then run `stretch_body_server --restart`.')
        return 'Run `stretch_body_server --restart` to run the installed version.'


def get_version_report() -> VersionReport:
    """Look up the installed version and ask the running server, if there is one, for its own."""
    report = VersionReport(installed=get_version_info())
    if not is_user_in_group('users'):
        report.no_running_reason = "Unknown: this user is not a member of the 'users' group, so it can't connect to the server."
        return report

    # Not a RobotClient, which needs the robot's params and tool: this has to work on a broken install too
    client = StretchBodyClient()
    try:
        if not client.startup(verbose=False, allow_different_user_connection=True):
            report.no_running_reason = 'No server is running.'
            return report
        report.server_found = True
        report.running = client.get_version_info()
        try:
            if not StretchBodyServer.is_server_owned_by_current_user():
                report.other_user = StretchBodyServer.get_server_owning_user()
        except (KeyError, OSError):
            pass # The socket's owner has no user name, or the server just stopped
    finally:
        client.stop()

    if report.running is None:
        report.no_running_reason = 'Unknown: the server did not report its version. It likely predates version reporting.'
    return report
