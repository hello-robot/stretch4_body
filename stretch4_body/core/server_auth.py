#!/usr/bin/env python3
"""
CURVE authentication and encryption for the Stretch Body Server's network (TCP) endpoints.

The server's sockets carry pickled Python objects, so any peer that can send to them can run
code on the robot. When `robot.server.enable_network_auth` is on, the TCP endpoints use ZMQ's
CURVE mechanism (CurveZMQ, elliptic-curve keys, like SSH keys):

* The robot has a server keypair. Each remote machine pins the robot's server public key,
  so a client only ever talks to the robot it expects, and all traffic is encrypted.
* Each remote machine has its own client keypair. The robot only accepts clients whose
  public key has been added to its authorized_clients folder.

The local IPC endpoints are not affected: they stay reachable only to local users, as before.

Secret keys live in plain files readable only by their owner (mode 0600, in a 0700 folder), as
SSH keys do. A desktop keychain isn't used because the server runs as a headless systemd
service, where no unlocked keychain is available, and ZMQ needs the raw secret key in memory
anyway. Files that other users can read are refused.

Key folder, on both the robot and remote machines: ~/.config/stretch4_body/server_auth/

    server.key, server.key_secret     the robot's server keypair (robot only)
    authorized_clients/<name>.key     public keys of clients the robot accepts (robot only)
    client.key, client.key_secret     this machine's client keypair (remote machines)
    known_servers/<host>.key          pinned server public key of each robot it connects to

Manage these files with the `stretch_body_server_auth` tool.
"""

import os
import re
import stat
from pathlib import Path

import zmq
import zmq.auth
from zmq.utils import z85

AUTH_TOOL = "stretch_body_server_auth"

SERVER_KEY_NAME = "server"
CLIENT_KEY_NAME = "client"
AUTHORIZED_CLIENTS_DIR = "authorized_clients"
KNOWN_SERVERS_DIR = "known_servers"

_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$")
_HOST_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9.:_-]{0,252}$")


class AuthError(Exception):
    """Authentication keys are missing, malformed, or stored insecurely. The message says how to fix it."""


def default_auth_dir() -> Path:
    return Path.home() / ".config" / "stretch4_body" / "server_auth"


def _dir(auth_dir) -> Path:
    return Path(auth_dir) if auth_dir is not None else default_auth_dir()


# ---------------------------------------------------------------------------------------------
# Validation

def validate_public_key(key) -> bytes:
    """Return `key` as Z85 bytes if it is a valid 40-character CURVE public key, else raise AuthError."""
    if isinstance(key, str):
        key = key.strip().encode("ascii", errors="replace")
    if not isinstance(key, bytes) or len(key) != 40:
        raise AuthError("A CURVE public key is 40 characters long (Z85 encoded), for example as printed by "
                        f"`{AUTH_TOOL} server-key` or `{AUTH_TOOL} client-init`.")
    try:
        decoded = z85.decode(key)
    except Exception:
        decoded = None
    if decoded is None or len(decoded) != 32:
        raise AuthError(f"{key.decode('ascii', errors='replace')!r} is not a valid Z85-encoded CURVE public key.")
    return key


def validate_name(name: str) -> str:
    if not isinstance(name, str) or not _NAME_RE.match(name):
        raise AuthError(f"Invalid client name {name!r}: use 1-64 letters, digits, '.', '_' or '-', starting with a letter or digit.")
    return name


def validate_host(host: str) -> str:
    if not isinstance(host, str) or not _HOST_RE.match(host) or ".." in host:
        raise AuthError(f"Invalid host {host!r}: give the robot's IP address or hostname exactly as passed to RobotClient(ip_address=...).")
    return host


# ---------------------------------------------------------------------------------------------
# Private file handling

def _ensure_private_dir(path: Path) -> Path:
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    st = path.stat()
    if st.st_uid != os.getuid():
        raise AuthError(f"{path} is owned by another user. It must belong to the user that runs the server or client.")
    if stat.S_IMODE(st.st_mode) & 0o077:
        os.chmod(path, 0o700)
    return path


def _check_private_file(path: Path) -> None:
    """Refuse a secret key file that is not owned by this user or that others can read or write, as ssh does."""
    st = path.stat()
    if st.st_uid != os.getuid():
        raise AuthError(f"Refusing to use {path}: it is owned by another user.")
    if stat.S_IMODE(st.st_mode) & 0o077:
        raise AuthError(f"Refusing to use {path}: other users can access it. Run `chmod 600 {path}`, "
                        "and if others may have copied it, generate a new key.")


def _write_file(path: Path, text: str, secret: bool, overwrite: bool) -> None:
    flags = os.O_WRONLY | os.O_CREAT | (os.O_TRUNC if overwrite else os.O_EXCL)
    mode = 0o600 if secret else 0o644
    try:
        fd = os.open(path, flags, mode)
    except FileExistsError:
        raise AuthError(f"{path} already exists. Pass --force to replace it.")
    with os.fdopen(fd, "w") as f:
        f.write(text)
    os.chmod(path, mode)  # O_CREAT's mode is masked by umask and isn't applied to an existing file


def _cert_text(public_key: bytes, secret_key: bytes | None = None) -> str:
    # The ZPL certificate format zmq.auth.load_certificate(s) reads.
    text = ("#   ZMQ CURVE certificate for the Stretch Body Server. Generated by stretch_body_server_auth.\n"
            "metadata\n"
            "curve\n"
            f"    public-key = \"{public_key.decode('ascii')}\"\n")
    if secret_key is not None:
        text += f"    secret-key = \"{secret_key.decode('ascii')}\"\n"
    return text


def _generate_keypair(directory: Path, name: str, overwrite: bool) -> bytes:
    _ensure_private_dir(directory)
    public_file = directory / f"{name}.key"
    secret_file = directory / f"{name}.key_secret"
    if not overwrite and (public_file.exists() or secret_file.exists()):
        raise AuthError(f"A {name} key already exists in {directory}. Pass --force to replace it.")
    public_key, secret_key = zmq.curve_keypair()
    _write_file(secret_file, _cert_text(public_key, secret_key), secret=True, overwrite=overwrite)
    _write_file(public_file, _cert_text(public_key), secret=False, overwrite=overwrite)
    return public_key


def _load_keypair(directory: Path, name: str) -> tuple[bytes, bytes]:
    secret_file = directory / f"{name}.key_secret"
    if not secret_file.exists():
        raise FileNotFoundError(secret_file)
    _check_private_file(directory)
    _check_private_file(secret_file)
    try:
        public_key, secret_key = zmq.auth.load_certificate(secret_file)
    except Exception as e:
        raise AuthError(f"Could not read {secret_file}: {e}")
    if secret_key is None:
        raise AuthError(f"{secret_file} has no secret key.")
    validate_public_key(public_key)
    return public_key, secret_key


def _read_public_key(path: Path) -> bytes:
    try:
        public_key, _ = zmq.auth.load_certificate(path)
    except Exception as e:
        raise AuthError(f"Could not read {path}: {e}")
    return validate_public_key(public_key)


# ---------------------------------------------------------------------------------------------
# Robot (server) side

def generate_server_keypair(auth_dir=None, overwrite=False) -> bytes:
    d = _ensure_private_dir(_dir(auth_dir))
    _ensure_private_dir(d / AUTHORIZED_CLIENTS_DIR)
    return _generate_keypair(d, SERVER_KEY_NAME, overwrite)


def server_public_key(auth_dir=None) -> bytes | None:
    path = _dir(auth_dir) / f"{SERVER_KEY_NAME}.key"
    return _read_public_key(path) if path.exists() else None


def authorize_client(name: str, public_key, auth_dir=None, overwrite=False) -> Path:
    validate_name(name)
    key = validate_public_key(public_key)
    d = _ensure_private_dir(_ensure_private_dir(_dir(auth_dir)) / AUTHORIZED_CLIENTS_DIR)
    for existing_name, existing_key in list_authorized_clients(auth_dir).items():
        if existing_key == key and existing_name != name:
            raise AuthError(f"That key is already authorized as {existing_name!r}.")
    path = d / f"{name}.key"
    _write_file(path, _cert_text(key), secret=False, overwrite=overwrite)
    return path


def revoke_client(name: str, auth_dir=None) -> bool:
    validate_name(name)
    path = _dir(auth_dir) / AUTHORIZED_CLIENTS_DIR / f"{name}.key"
    if path.exists():
        path.unlink()
        return True
    return False


def list_authorized_clients(auth_dir=None) -> dict[str, bytes]:
    d = _dir(auth_dir) / AUTHORIZED_CLIENTS_DIR
    if not d.is_dir():
        return {}
    return {p.stem: _read_public_key(p) for p in sorted(d.glob("*.key"))}


class ServerAuth:
    """
    Loads the robot's server keypair and runs the ZAP authenticator that admits only authorized
    client keys. Call `start()` before binding any CURVE endpoint: with no ZAP handler running,
    libzmq accepts every CURVE client that knows the server's public key.
    """

    def __init__(self, context: zmq.Context, logger, auth_dir=None):
        self.context = context
        self.logger = logger
        self.auth_dir = _dir(auth_dir)
        self.authenticator = None
        self.public_key = None
        self._secret_key = None

    def start(self) -> None:
        """Load keys and start the authenticator. Raises AuthError with setup instructions on failure."""
        try:
            self.public_key, self._secret_key = _load_keypair(self.auth_dir, SERVER_KEY_NAME)
        except FileNotFoundError:
            raise AuthError(f"robot.server.enable_network_auth is on, but this robot has no server key in {self.auth_dir}.\n"
                            + server_setup_instructions())

        clients_dir = _ensure_private_dir(self.auth_dir / AUTHORIZED_CLIENTS_DIR)
        clients = list_authorized_clients(self.auth_dir)

        from zmq.auth.thread import ThreadAuthenticator
        self.authenticator = ThreadAuthenticator(self.context, log=self.logger.getChild("auth"))
        self.authenticator.start()
        # Only CURVE clients whose public key is in clients_dir are admitted.
        self.authenticator.configure_curve(domain="*", location=str(clients_dir))
        if not self.authenticator.is_alive():
            raise AuthError("The ZMQ authenticator thread failed to start.")

        self.logger.info(f"Stretch Body Server network authentication is ON (server key {self.public_key.decode()}). "
                         f"{len(clients)} authorized client(s): {', '.join(clients) or 'none'}.")
        if not clients:
            self.logger.warning("No remote clients are authorized yet, so none can connect. "
                                f"Authorize one with `{AUTH_TOOL} authorize <name> '<client_public_key>'`, then restart the server.")

    def is_alive(self) -> bool:
        return self.authenticator is not None and self.authenticator.is_alive()

    def secure_socket(self, sock: zmq.Socket) -> None:
        """Make endpoints bound on `sock` from now on require CURVE. Endpoints bound earlier keep their mechanism."""
        sock.curve_secretkey = self._secret_key
        sock.curve_publickey = self.public_key
        sock.curve_server = True

    def stop(self) -> None:
        if self.authenticator is not None:
            try:
                self.authenticator.stop()
            except Exception:
                pass
            self.authenticator = None


# ---------------------------------------------------------------------------------------------
# Remote machine (client) side

def generate_client_keypair(auth_dir=None, overwrite=False) -> bytes:
    return _generate_keypair(_ensure_private_dir(_dir(auth_dir)), CLIENT_KEY_NAME, overwrite)


def client_public_key(auth_dir=None) -> bytes | None:
    path = _dir(auth_dir) / f"{CLIENT_KEY_NAME}.key"
    return _read_public_key(path) if path.exists() else None


def trust_server(host: str, public_key, auth_dir=None, overwrite=False) -> Path:
    validate_host(host)
    key = validate_public_key(public_key)
    d = _ensure_private_dir(_ensure_private_dir(_dir(auth_dir)) / KNOWN_SERVERS_DIR)
    path = d / f"{host}.key"
    if path.exists() and not overwrite and _read_public_key(path) != key:
        raise AuthError(f"A different server key is already pinned for {host}. If the robot's key was "
                        "deliberately regenerated, pass --force to replace it; otherwise someone may be impersonating the robot.")
    _write_file(path, _cert_text(key), secret=False, overwrite=True)
    return path


def forget_server(host: str, auth_dir=None) -> bool:
    validate_host(host)
    path = _dir(auth_dir) / KNOWN_SERVERS_DIR / f"{host}.key"
    if path.exists():
        path.unlink()
        return True
    return False


def list_known_servers(auth_dir=None) -> dict[str, bytes]:
    d = _dir(auth_dir) / KNOWN_SERVERS_DIR
    if not d.is_dir():
        return {}
    return {p.name[:-len(".key")]: _read_public_key(p) for p in sorted(d.glob("*.key"))}


def client_curve_keys(host: str, auth_dir=None) -> tuple[bytes, bytes, bytes] | None:
    """
    The (client public, client secret, server public) keys for connecting to `host`, or None if no
    server key is pinned for `host`. Once a key is pinned the client always uses CURVE for that host,
    so it can't be silently downgraded to an unauthenticated connection.
    """
    d = _dir(auth_dir)
    try:
        validate_host(host)
    except AuthError:
        return None
    pinned = d / KNOWN_SERVERS_DIR / f"{host}.key"
    if not pinned.exists():
        return None
    server_key = _read_public_key(pinned)
    try:
        public_key, secret_key = _load_keypair(d, CLIENT_KEY_NAME)
    except FileNotFoundError:
        raise AuthError(f"A server key is pinned for {host}, but this machine has no client key. "
                        f"Run `{AUTH_TOOL} client-init`, then authorize the printed key on the robot.")
    return public_key, secret_key, server_key


def secure_client_socket(sock: zmq.Socket, keys: tuple[bytes, bytes, bytes]) -> None:
    public_key, secret_key, server_key = keys
    sock.curve_publickey = public_key
    sock.curve_secretkey = secret_key
    sock.curve_serverkey = server_key


# ---------------------------------------------------------------------------------------------
# Instructions

def server_setup_instructions() -> str:
    return f"""To set up network authentication:

  On the robot:
    1. {AUTH_TOOL} server-init                       # creates the robot's key, prints its public key
    2. In $HELLO_FLEET_PATH/$HELLO_FLEET_ID/stretch_user_params.yaml set:
         robot:
           server:
             enable_network_access: '*'   # or one of the robot's IP addresses
             enable_network_auth: True

  On each remote machine:
    3. {AUTH_TOOL} client-init                       # creates this machine's key, prints its public key
    4. {AUTH_TOOL} trust <robot_ip> '<server_public_key_from_step_1>'

  On the robot:
    5. {AUTH_TOOL} authorize <machine_name> '<client_public_key_from_step_3>'
    6. stretch_body_server --restart

Keep keys in single quotes: they contain characters the shell would interpret.
Copy the robot's public key over a channel you trust, e.g. `ssh <user>@<robot_ip> {AUTH_TOOL} server-key`."""
