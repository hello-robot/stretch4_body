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
import socket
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


ZAP_DOMAIN = b"stretch_body_server"
ZAP_ENDPOINT = "inproc://zeromq.zap.01" # fixed by RFC 27; libzmq looks for the handler here


class ServerAuth:
    """
    Loads the robot's server keypair and admits only CURVE clients whose public key is authorized.

    libzmq asks a ZAP handler (RFC 27) to approve each CURVE connection, but if no handler is bound
    it admits every client that knows the server's public key. Two layers keep connections refused
    whenever the handler isn't running:

    1. Endpoints secured by `secure_socket()` set ZMQ_ZAP_ENFORCE_DOMAIN, so libzmq itself refuses
       them while no handler is bound.
    2. The handler is not a separate thread that could die on its own: its socket belongs to the
       server, and `process_requests()` answers requests from the server's own loop. It exists from
       `start()` until `stop()`, which runs after the secured sockets are closed. If the loop stops
       servicing it, handshakes wait and no client gets in.
    """

    def __init__(self, context: zmq.Context, logger, auth_dir=None):
        self.context = context
        self.logger = logger
        self.auth_dir = _dir(auth_dir)
        self.zap_socket = None
        self.public_key = None
        self._secret_key = None
        self._clients = {} # raw 32-byte client public key -> client name
        self._log_throttle = LogThrottle()

    def start(self) -> None:
        """Load keys and bind the ZAP handler. Raises AuthError with setup instructions on failure."""
        try:
            self.public_key, self._secret_key = _load_keypair(self.auth_dir, SERVER_KEY_NAME)
        except FileNotFoundError:
            raise AuthError(f"robot.server.enable_network_auth is on, but this robot has no server key in {self.auth_dir}.\n"
                            + server_setup_instructions())

        _ensure_private_dir(self.auth_dir / AUTHORIZED_CLIENTS_DIR)
        clients = list_authorized_clients(self.auth_dir)
        self._clients = {z85.decode(key): name for name, key in clients.items()}

        self.zap_socket = self.context.socket(zmq.REP)
        self.zap_socket.linger = 0
        try:
            self.zap_socket.bind(ZAP_ENDPOINT)
        except zmq.ZMQError as e:
            self.zap_socket.close()
            self.zap_socket = None
            raise AuthError(f"Could not start the ZMQ authenticator: {e}")

        self.logger.info(f"Stretch Body Server network authentication is ON (server key {self.public_key.decode()}). "
                         f"{len(clients)} authorized client(s): {', '.join(clients) or 'none'}.")
        if not clients:
            self.logger.warning("No remote clients are authorized yet, so none can connect. "
                                f"Authorize one with `{AUTH_TOOL} authorize <name> '<client_public_key>'`, then restart the server.")

    def process_requests(self) -> None:
        """Answer every pending ZAP request. Call this from the server loop, every cycle."""
        if self.zap_socket is None:
            return
        while True:
            try:
                msg = self.zap_socket.recv_multipart(flags=zmq.NOBLOCK)
            except zmq.Again:
                return
            self.zap_socket.send_multipart(self._zap_reply(msg))

    def _zap_reply(self, msg: list[bytes]) -> list[bytes]:
        """
        ZAP (RFC 27) request: version, request id, domain, address, identity, mechanism, credentials...
        Reply: version, request id, status code, status text, user id, metadata.
        Anything other than an authorized CURVE key on our domain is denied.
        """
        request_id = msg[1] if len(msg) > 1 else b""
        try:
            version, _, domain, address, _, mechanism, *credentials = msg
            if version != b"1.0":
                return [b"1.0", request_id, b"500", b"Unsupported ZAP version", b"", b""]
            if domain != ZAP_DOMAIN or mechanism != b"CURVE" or len(credentials) != 1:
                status, text, user = b"400", b"Not allowed", None
            else:
                user = self._clients.get(credentials[0])
                status, text = (b"200", b"OK") if user else (b"400", b"Unknown key")
            key = z85.encode(credentials[0]).decode() if len(credentials) == 1 and len(credentials[0]) == 32 else "?"
            client = f"{address.decode(errors='replace')} ({user or key})"
            if user:
                self.logger.info(f"Authenticated remote client {client}.")
            elif self._log_throttle.allow((address, key, text)):
                reason = ("its key is not authorized on this robot. To allow it, run "
                          f"`{AUTH_TOOL} authorize <name> '{key}'` and restart the server"
                          if text == b"Unknown key" else text.decode())
                self.logger.warning(f"Refused remote client {client}: {reason}. (Repeats are not logged for {self._log_throttle.period_s:.0f}s.)")
            return [b"1.0", request_id, status, text, (user or "").encode(), b""]
        except Exception as e:
            self.logger.error(f"Error while authenticating a client, refusing it: {e}")
            return [b"1.0", request_id, b"500", b"Internal error", b"", b""]

    def secure_socket(self, sock: zmq.Socket) -> None:
        """Make endpoints bound on `sock` from now on require CURVE. Endpoints bound earlier keep their mechanism."""
        if self.zap_socket is None:
            raise AuthError("Start the authenticator before securing a socket.")
        sock.curve_secretkey = self._secret_key
        sock.curve_publickey = self.public_key
        sock.curve_server = True
        sock.zap_domain = ZAP_DOMAIN
        try:
            sock.setsockopt(zmq.ZAP_ENFORCE_DOMAIN, 1)
        except (zmq.ZMQError, AttributeError):
            # Draft option missing from this libzmq; layer 2 (see class docstring) still applies.
            self.logger.debug("libzmq does not support ZMQ_ZAP_ENFORCE_DOMAIN.")

    def stop(self) -> None:
        """Unbind the ZAP handler. Call only after the sockets it secures are closed."""
        if self.zap_socket is not None:
            self.zap_socket.close(linger=0)
            self.zap_socket = None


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
# Explaining refused connections
#
# A refused CURVE handshake looks like a timeout to the application. The ZMQ socket monitor reports
# why it failed, and each cause shows up differently:
#
#   cause                                   client sees                   robot sees
#   client key not authorized               HANDSHAKE_FAILED_AUTH (400)   HANDSHAKE_FAILED_AUTH (+ ZAP log)
#   client pinned a different robot key     HANDSHAKE_FAILED_NO_DETAIL*   PROTOCOL_ERROR_ZMTP_CRYPTOGRAPHIC
#   auth on one side only                   PROTOCOL_ERROR_ZMTP_MECHANISM_MISMATCH on both
#   no server listening                     only CONNECT_RETRIED          nothing
#
#   * NO_DETAIL only means the peer dropped the handshake. When auth is on for one side only, both
#     sides notice at once and whichever hangs up first leaves the other with NO_DETAIL instead of
#     MECHANISM_MISMATCH. libzmq doesn't retry, so there's one sample. The client therefore asks the
#     robot which mechanism it requires (probe_server_mechanism) rather than trusting that race.

HANDSHAKE_EVENTS = (zmq.EVENT_CONNECTED | zmq.EVENT_CONNECT_RETRIED | zmq.EVENT_HANDSHAKE_SUCCEEDED
                    | zmq.EVENT_HANDSHAKE_FAILED_NO_DETAIL | zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL
                    | zmq.EVENT_HANDSHAKE_FAILED_AUTH)


class HandshakeMonitor:
    """Collects a socket's connection and handshake events. Create it before the socket binds or connects."""

    def __init__(self, sock: zmq.Socket):
        self.sock = sock
        self.monitor = sock.get_monitor_socket(HANDSHAKE_EVENTS)

    def read(self) -> list[tuple[int, int, str]]:
        """Pending events as (event, value, endpoint)."""
        from zmq.utils.monitor import recv_monitor_message
        events = []
        while self.monitor is not None:
            try:
                e = recv_monitor_message(self.monitor, flags=zmq.NOBLOCK)
            except zmq.Again:
                break
            except zmq.ZMQError:
                break
            events.append((int(e["event"]), int(e["value"]), e["endpoint"].decode(errors="replace")))
        return events

    def close(self) -> None:
        if self.monitor is None:
            return
        try:
            self.sock.disable_monitor()
        except zmq.ZMQError:
            pass
        self.monitor.close(linger=0)
        self.monitor = None


def probe_server_mechanism(endpoint: str, timeout: float = 1.0) -> bytes | None:
    """
    The security mechanism (b"NULL" or b"CURVE") the ZMQ server at `endpoint` ("tcp://host:port")
    requires, or None if it can't be told. Reads the server's ZMTP 3 greeting after sending only our
    signature and version, which is all ZMTP needs before the server sends its own; nothing else is
    sent, so the server just sees a client that hung up during the handshake.
    """
    try:
        host, port = endpoint.split("://", 1)[1].rsplit(":", 1)
        host = host.strip("[]")
        with socket.create_connection((host, int(port)), timeout=timeout) as s:
            s.settimeout(timeout)
            s.sendall(b"\xff" + b"\x00" * 8 + b"\x7f" + b"\x03")  # ZMTP signature + major version 3
            greeting = b""
            while len(greeting) < 64:
                chunk = s.recv(64 - len(greeting))
                if not chunk:
                    break
                greeting += chunk
    except (OSError, ValueError):
        return None
    if len(greeting) < 32 or greeting[0] != 0xFF or greeting[9] != 0x7F or greeting[10] < 3:
        return None
    return greeting[12:32].rstrip(b"\x00") or None


def _protocol_error_name(value: int) -> str:
    for name in dir(zmq):
        if name.startswith("PROTOCOL_ERROR_") and getattr(zmq, name) == value:
            return name
    return str(value)


def explain_client_refusal(events, host: str, used_auth: bool, client_key: bytes | None = None,
                           server_mechanism: bytes | None = None) -> str | None:
    """
    Why a client's connection to `host` failed, with how to fix it, from its HandshakeMonitor events
    and, if known, the mechanism the server requires (from probe_server_mechanism).
    None if the handshake never started (nothing listening, or the network is unreachable).
    """
    kinds = {}
    for event, value, _ in events:
        kinds.setdefault(event, value)

    if zmq.EVENT_HANDSHAKE_FAILED_AUTH in kinds:
        status = kinds[zmq.EVENT_HANDSHAKE_FAILED_AUTH]
        if status == 400:
            key = f"'{client_key.decode()}'" if client_key else "'<this machine's client key>'"
            return (f"The robot at {host} refused this machine's key: it is not authorized on the robot.\n"
                    f"To fix, on the robot run:\n"
                    f"    {AUTH_TOOL} authorize <name_for_this_machine> {key}\n"
                    f"    stretch_body_server --restart")
        return (f"The robot at {host} hit an error while checking this machine's key (status {status}). "
                "See its log with `stretch_body_server --logs`.")

    mismatch = kinds.get(zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL) == zmq.PROTOCOL_ERROR_ZMTP_MECHANISM_MISMATCH
    if server_mechanism is not None:
        mismatch = server_mechanism != (b"CURVE" if used_auth else b"NULL")
    if mismatch and used_auth:
        return (f"The robot at {host} does not require authentication (enable_network_auth is off on it), but this "
                f"machine has a server key pinned for {host}, so it only connects to it with authentication.\n"
                f"To fix, either turn on enable_network_auth on the robot (recommended), or run "
                f"`{AUTH_TOOL} untrust {host}` here to connect without authentication.")
    if mismatch:
        return (f"The robot at {host} requires authentication, but this machine has no server key pinned for '{host}'.\n"
                f"If you pinned it under a different address or hostname, connect with exactly that address. Otherwise:\n"
                f"    {AUTH_TOOL} client-init      # then authorize the printed key on the robot\n"
                f"    {AUTH_TOOL} trust {host} '<robot_server_key>'   # from `{AUTH_TOOL} server-key` on the robot")

    crypto = kinds.get(zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL) == zmq.PROTOCOL_ERROR_ZMTP_CRYPTOGRAPHIC
    if used_auth and server_mechanism in (b"CURVE", None) and (zmq.EVENT_HANDSHAKE_FAILED_NO_DETAIL in kinds or crypto):
        # The robot drops a handshake it can't decrypt without saying why, so this is the likely cause, not a certain one.
        return (f"The robot at {host} dropped the encrypted handshake. Most likely, the server key pinned here for {host} "
                f"does not match the robot's key: either the robot's key was regenerated, or a different machine is answering at {host}.\n"
                f"Compare `{AUTH_TOOL} server-key` on the robot with `{AUTH_TOOL} list` here. Only if you know why it "
                f"changed, re-pin it with `{AUTH_TOOL} trust {host} '<robot_server_key>' --force`.")

    if zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL in kinds:
        name = _protocol_error_name(kinds[zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL])
        return (f"The handshake with the robot at {host} failed ({name}). Check that both machines run "
                "compatible versions of stretch4_body.")
    if zmq.EVENT_HANDSHAKE_FAILED_NO_DETAIL in kinds:
        return f"The robot at {host} closed the connection during the handshake. See its log with `stretch_body_server --logs`."
    if zmq.EVENT_HANDSHAKE_SUCCEEDED in kinds:
        return (f"Connected to the robot at {host}{' and authenticated' if used_auth else ''}, but its server did not "
                "answer in time. It may be busy or stalled; see its log with `stretch_body_server --logs`.")
    if zmq.EVENT_CONNECTED in kinds:
        return (f"Reached the robot at {host}, but it did not complete the handshake in time. Its server may be busy "
                "or stalled; see its log with `stretch_body_server --logs`.")
    return None


def explain_server_refusal(event: int, value: int, auth_enabled: bool, server_key: bytes | None = None) -> str | None:
    """Why this server refused a remote client, from one HandshakeMonitor event. None if it isn't a refusal worth logging."""
    if event == zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL and value == zmq.PROTOCOL_ERROR_ZMTP_MECHANISM_MISMATCH:
        if auth_enabled:
            return ("Refused a remote client: it connected without authentication, but enable_network_auth is on. "
                    f"That machine needs keys: `{AUTH_TOOL} client-init` and `{AUTH_TOOL} trust <robot_ip> '<key>'` on it, "
                    f"and `{AUTH_TOOL} authorize` here.")
        return ("Refused a remote client: it requires authentication (it has a key pinned for this robot), but "
                "enable_network_auth is off here. Turn it on, or have that machine run "
                f"`{AUTH_TOOL} untrust <robot_ip>`.")
    if event == zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL and value == zmq.PROTOCOL_ERROR_ZMTP_CRYPTOGRAPHIC:
        current = f" ({server_key.decode()})" if server_key else ""
        return ("Refused a remote client: could not decrypt its handshake. It most likely pinned a different server "
                f"key for this robot than the current one{current}. On that machine, compare with `{AUTH_TOOL} list`.")
    if event == zmq.EVENT_HANDSHAKE_FAILED_PROTOCOL:
        return f"Refused a remote client: handshake protocol error {_protocol_error_name(value)}."
    if event == zmq.EVENT_HANDSHAKE_FAILED_NO_DETAIL:
        # Also what the robot sees when auth is on for one side only and the client hung up first.
        return ("A remote client dropped its connection during the handshake. This usually means its authentication "
                "settings don't match this robot's; the error shown on that machine says exactly why.")
    # HANDSHAKE_FAILED_AUTH is logged by ServerAuth with the client's address and key.
    return None


class LogThrottle:
    """Lets each distinct message through at most once per `period_s`, so a client retrying every 100 ms can't flood the log."""

    def __init__(self, period_s: float = 10.0):
        self.period_s = period_s
        self._last = {}

    def allow(self, key) -> bool:
        import time
        now = time.monotonic()
        if now - self._last.get(key, -1e9) < self.period_s:
            return False
        self._last[key] = now
        return True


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
