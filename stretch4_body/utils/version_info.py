"""Which stretch4_body this is: its version, and the git commit of an editable install."""
import json
import os
import subprocess
from importlib.metadata import distribution

import stretch4_body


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
