#!/usr/bin/env python3

import logging
import os
import socket
import threading
import time
import pytest
import zmq

from stretch4_body.core.client_server import (
    StretchBodyServer,
    StretchBodyClient,
    NotConnectedError,
    LEASE_TIMEOUT
)

# Keep reference to the original ZMQ methods for delegation
_original_bind = zmq.Socket.bind
_original_connect = zmq.Socket.connect


def find_free_port():
    """Helper to find a free TCP port."""
    s = socket.socket()
    s.bind(('', 0))
    port = s.getsockname()[1]
    s.close()
    return port


@pytest.fixture(autouse=True)
def mock_network_env(monkeypatch, tmp_path):
    """
    Isolate the test environment using monkeypatch.
    Creates unique temporary directory for IPC socket files
    and allocates free ephemeral TCP ports to prevent any collision
    with system-wide server instances.
    """
    # Force is_user_in_group to always return True for tests
    monkeypatch.setattr("stretch4_body.core.client_server.is_user_in_group", lambda group: True)
    monkeypatch.setattr("stretch4_body.utils.file_access_utils.is_user_in_group", lambda group: True)

    # Isolated temporary folder for socket paths
    socket_dir = str(tmp_path / "stretch_zmq")
    monkeypatch.setattr("stretch4_body.core.client_server.SERVER_ZMQ_SOCKET_DIR", socket_dir)
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_ADMIN", f"{socket_dir}/port_admin")
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_COMMAND", f"{socket_dir}/port_command")
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_STATUS", f"{socket_dir}/port_status")

    # Allocate ephemeral ports
    admin_port = find_free_port()
    cmd_port = find_free_port()
    status_port = find_free_port()

    def mock_bind_impl(self, addr):
        if "23114" in addr:
            addr = addr.replace("23114", str(admin_port))
        elif "23115" in addr:
            addr = addr.replace("23115", str(cmd_port))
        elif "23116" in addr:
            addr = addr.replace("23116", str(status_port))
        return _original_bind(self, addr)

    def mock_connect_impl(self, addr):
        if "23114" in addr:
            addr = addr.replace("23114", str(admin_port))
        elif "23115" in addr:
            addr = addr.replace("23115", str(cmd_port))
        elif "23116" in addr:
            addr = addr.replace("23116", str(status_port))
        return _original_connect(self, addr)

    monkeypatch.setattr(zmq.Socket, "bind", mock_bind_impl)
    monkeypatch.setattr(zmq.Socket, "connect", mock_connect_impl)


@pytest.fixture
def running_server():
    """
    Yields a started StretchBodyServer instance and runs its message dispatch loop
    in a background thread. Automatically stops the server on cleanup.
    """
    server = StretchBodyServer()
    assert server.startup() is True

    last_cmds = []
    last_admin_msgs = []
    stop_event = threading.Event()

    def cb_cmd(cmd_dict):
        last_cmds.append(cmd_dict)
        return []

    def cb_admin(msg):
        last_admin_msgs.append(msg)

    def loop():
        while not stop_event.is_set():
            try:
                server.dispatch_admin_messages(cb_admin)
                server.dispatch_command_messages(cb_cmd, is_routine_active=False)
            except Exception:
                pass
            time.sleep(0.005)

    t = threading.Thread(target=loop, daemon=True)
    t.start()

    yield server, last_cmds, last_admin_msgs

    stop_event.set()
    t.join(timeout=1.0)
    server.stop()


def test_basic_connect_disconnect(running_server):
    """
    Test that StretchBodyClient can connect, ping, send a command,
    and disconnect cleanly from StretchBodyServer.
    """
    server, last_cmds, last_admin_msgs = running_server

    client = StretchBodyClient()
    assert client.startup(verbose=False) is True
    assert client.connected is True

    # Test admin ping command
    assert client.do_send_recv_admin_str(b"ping") == b"ping"

    # Test basic command sending
    test_cmd = {"device": "arm", "val": 42}
    client._do_send_cmd(test_cmd)

    # Allow background dispatch to process the command
    time.sleep(0.05)
    assert len(last_cmds) == 1
    assert last_cmds[0] == test_cmd

    # Clean disconnect
    client.stop()
    assert client.connected is False


def test_reconnection(running_server):
    """
    Test subsequent client connect and disconnect actions in the same session.
    """
    server, last_cmds, last_admin_msgs = running_server

    # First connection
    client1 = StretchBodyClient(name="client_1")
    assert client1.startup(verbose=False) is True
    assert client1.connected is True
    client1.stop()
    assert client1.connected is False

    # Immediate second connection
    client2 = StretchBodyClient(name="client_2")
    assert client2.startup(verbose=False) is True
    assert client2.connected is True
    client2.stop()


def test_multiple_clients(running_server):
    """
    Test multiple clients connecting to the same server simultaneously.
    """
    server, last_cmds, last_admin_msgs = running_server

    c1 = StretchBodyClient(name="c1")
    c2 = StretchBodyClient(name="c2")

    assert c1.startup(verbose=False) is True
    assert c2.startup(verbose=False) is True

    assert c1.do_send_recv_admin_str(b"ping") == b"ping"
    assert c2.do_send_recv_admin_str(b"ping") == b"ping"

    c1.stop()
    c2.stop()


def test_lease_priority_and_expiry(running_server):
    """
    Verify the server's command lease prioritization, rejection,
    priority override, and expiration logic.
    """
    server, last_cmds, last_admin_msgs = running_server

    c_low = StretchBodyClient(name="client_low")
    c_high = StretchBodyClient(name="client_high")

    assert c_low.startup(verbose=False) is True
    assert c_high.startup(verbose=False) is True

    # 1. c_low sends low-priority command (priority=1) -> gets lease
    c_low._do_send_cmd({"cmd": "low_cmd"}, priority=1)
    time.sleep(0.05)
    assert len(last_cmds) == 1
    assert last_cmds[-1] == {"cmd": "low_cmd"}
    assert server.lease_holder_id == c_low.client_id
    assert server.lease_holder_priority == 1

    # 2. c_high sends equal or lower priority command (priority=1) -> rejected/ignored
    c_high._do_send_cmd({"cmd": "rejected_cmd"}, priority=1)
    time.sleep(0.05)
    # The last_cmds list shouldn't grow, since it should be rejected because c_low holds lease
    assert len(last_cmds) == 1

    # 3. c_high sends HIGHER priority command (priority=2) -> overrides lease
    c_high._do_send_cmd({"cmd": "high_cmd"}, priority=2)
    time.sleep(0.05)
    assert len(last_cmds) == 2
    assert last_cmds[-1] == {"cmd": "high_cmd"}
    assert server.lease_holder_id == c_high.client_id
    assert server.lease_holder_priority == 2

    # 4. Wait for lease to expire (LEASE_TIMEOUT is 1.1s)
    # Let's wait slightly more than 1.1s
    time.sleep(LEASE_TIMEOUT + 0.1)

    # 5. Now any client can grab the lease again. c_low sends a low priority command -> succeeds!
    c_low._do_send_cmd({"cmd": "fresh_cmd"}, priority=1)
    time.sleep(0.05)
    assert len(last_cmds) == 3
    assert last_cmds[-1] == {"cmd": "fresh_cmd"}
    assert server.lease_holder_id == c_low.client_id

    c_low.stop()
    c_high.stop()


def test_command_conflation(running_server):
    """
    Test that when commands are sent rapidly, sequence numbers increment
    and the server processes them.
    """
    server, last_cmds, last_admin_msgs = running_server

    client = StretchBodyClient()
    assert client.startup(verbose=False) is True
    # Allow ZMQ PUB/SUB subscription handshake to complete before publishing
    time.sleep(0.1)

    # Send 5 commands rapidly
    for i in range(5):
        client._do_send_cmd({"cmd": f"msg_{i}"})

    time.sleep(0.1)
    # Since CONFLATE is on, we might not receive all of them, but we should receive at least the last one.
    assert len(last_cmds) >= 1
    assert last_cmds[-1] == {"cmd": "msg_4"}

    client.stop()


def test_multiple_servers(tmp_path, monkeypatch):
    """
    Verify that two independent servers can start on completely different paths
    without interfering with each other's sockets or locks.
    """
    # Server 1 environment
    dir1 = str(tmp_path / "server1")
    os.makedirs(dir1, exist_ok=True)
    
    # Server 2 environment
    dir2 = str(tmp_path / "server2")
    os.makedirs(dir2, exist_ok=True)

    # Allocate non-conflicting dynamic ports
    s1_admin = find_free_port()
    s1_cmd = find_free_port()
    s1_status = find_free_port()

    s2_admin = find_free_port()
    s2_cmd = find_free_port()
    s2_status = find_free_port()

    # Define Server 1 with its own unique ports and paths
    server1 = StretchBodyServer()
    
    # Patch server1 socket bindings
    def s1_bind_impl(self, addr):
        if "23114" in addr:
            addr = f"tcp://*:{s1_admin}"
        elif "23115" in addr:
            addr = f"tcp://*:{s1_cmd}"
        elif "23116" in addr:
            addr = f"tcp://*:{s1_status}"
        return _original_bind(self, addr)

    # Define Server 2 with its own unique ports and paths
    server2 = StretchBodyServer()

    def s2_bind_impl(self, addr):
        if "23114" in addr:
            addr = f"tcp://*:{s2_admin}"
        elif "23115" in addr:
            addr = f"tcp://*:{s2_cmd}"
        elif "23116" in addr:
            addr = f"tcp://*:{s2_status}"
        return _original_bind(self, addr)

    # Startup server 1
    with monkeypatch.context() as mctx:
        mctx.setattr("stretch4_body.core.client_server.SERVER_ZMQ_SOCKET_DIR", dir1)
        mctx.setattr("stretch4_body.core.client_server.PORT_ADMIN", f"{dir1}/port_admin")
        mctx.setattr("stretch4_body.core.client_server.PORT_COMMAND", f"{dir1}/port_command")
        mctx.setattr("stretch4_body.core.client_server.PORT_STATUS", f"{dir1}/port_status")
        mctx.setattr(zmq.Socket, "bind", s1_bind_impl)
        assert server1.startup() is True

    # Startup server 2 simultaneously
    with monkeypatch.context() as mctx:
        mctx.setattr("stretch4_body.core.client_server.SERVER_ZMQ_SOCKET_DIR", dir2)
        mctx.setattr("stretch4_body.core.client_server.PORT_ADMIN", f"{dir2}/port_admin")
        mctx.setattr("stretch4_body.core.client_server.PORT_COMMAND", f"{dir2}/port_command")
        mctx.setattr("stretch4_body.core.client_server.PORT_STATUS", f"{dir2}/port_status")
        mctx.setattr(zmq.Socket, "bind", s2_bind_impl)
        assert server2.startup() is True

    # Stop both servers cleanly
    server1.stop()
    server2.stop()


def test_connection_failures_gracefully():
    """
    Verify client handling when the server is offline or not running.
    """
    client = StretchBodyClient()
    # Startup should return False gracefully and print a message without crashes
    assert client.startup(verbose=False) is False
    assert client.connected is False


def test_require_connection_decorator():
    """
    Verify that calling connection-requiring methods on an unconnected client
    raises NotConnectedError.
    """
    client = StretchBodyClient()
    # We force the is_valid attribute to be False to raise NotConnectedError
    # (or leave it undefined, which also triggers NotConnectedError)
    with pytest.raises(NotConnectedError):
        client._do_send_cmd({"cmd": "noop"})

    with pytest.raises(NotConnectedError):
        client._do_recv_status()


if __name__ == '__main__':
    pytest.main([__file__])


def _bound_addresses(monkeypatch, server):
    """Start `server` and return the addresses its sockets were bound to."""
    bound = []
    current_bind = zmq.Socket.bind

    def recording_bind(self, addr):
        bound.append(addr)
        return current_bind(self, addr)

    monkeypatch.setattr(zmq.Socket, "bind", recording_bind)
    try:
        assert server.startup() is True
    finally:
        server.stop()
    return bound


def test_network_access_disabled_by_default(monkeypatch):
    bound = _bound_addresses(monkeypatch, StretchBodyServer())
    assert len(bound) == 3
    assert all(addr.startswith("ipc://") for addr in bound)


@pytest.mark.parametrize("host", ["*", "127.0.0.1"])
def test_network_access_binds_tcp_to_given_host(monkeypatch, host):
    bound = _bound_addresses(monkeypatch, StretchBodyServer(enable_network_access=host))
    tcp = sorted(addr for addr in bound if addr.startswith("tcp://"))
    assert tcp == [f"tcp://{host}:23114", f"tcp://{host}:23115", f"tcp://{host}:23116"]
    assert sum(addr.startswith("ipc://") for addr in bound) == 3


def test_network_access_to_specific_host_is_reachable(monkeypatch):
    server = StretchBodyServer(enable_network_access="127.0.0.1")
    assert server.startup() is True
    try:
        client = StretchBodyClient(ip_address="127.0.0.1")

        # A remote client must not check ownership of this machine's local IPC socket file
        def fail_ownership_check():
            raise AssertionError("ownership check must be skipped for remote clients")
        monkeypatch.setattr(StretchBodyServer, "is_server_owned_by_current_user", staticmethod(fail_ownership_check))
        # Answer one ping on the admin socket from a background thread
        t = threading.Thread(target=lambda: [server.dispatch_admin_messages(lambda m: None) or time.sleep(0.01) for _ in range(100)], daemon=True)
        t.start()
        assert client.startup() is True
        client.stop()
        t.join(timeout=2.0)
    finally:
        server.stop()


@pytest.mark.parametrize("value", [True, 1, "", "   "])
def test_network_access_rejects_invalid_values(value):
    server = StretchBodyServer(enable_network_access=value)
    assert server.startup() is False
    server.stop()


def test_network_access_unassigned_ip_fails_startup():
    # 192.0.2.0/24 is reserved for documentation, so it is never assigned to this machine
    server = StretchBodyServer(enable_network_access="192.0.2.1")
    assert server.startup() is False
    server.stop()


class _ListHandler(logging.Handler):
    def __init__(self):
        super().__init__(level=logging.ERROR)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())


def _client_startup_errors(client):
    """Run client.startup() and return the error text it logged."""
    handler = _ListHandler()
    logger = logging.getLogger("stretch_body_client")
    logger.addHandler(handler)
    try:
        assert client.startup() is False
    finally:
        logger.removeHandler(handler)
    return "\n".join(handler.messages)


def test_remote_client_failure_mentions_network_access_flag():
    text = _client_startup_errors(StretchBodyClient(ip_address="127.0.0.1"))
    assert "enable_network_access" in text
    assert "127.0.0.1" in text


def test_local_client_failure_does_not_mention_network_access_flag():
    text = _client_startup_errors(StretchBodyClient())
    assert "Not able to connect" in text
    assert "enable_network_access" not in text


def test_remote_failure_expands_fleet_path_when_targeting_this_robot(monkeypatch):
    monkeypatch.setenv("HELLO_FLEET_PATH", "/home/hello/stretch_user")
    monkeypatch.setenv("HELLO_FLEET_ID", "stretch-se4-1234")
    text = _client_startup_errors(StretchBodyClient(ip_address="127.0.0.1"))
    assert "On this robot, in /home/hello/stretch_user/stretch-se4-1234/stretch_user_params.yaml" in text
    assert "${HELLO_FLEET_PATH}" not in text


def test_remote_failure_keeps_fleet_variables_for_another_machine(monkeypatch):
    # Even on a robot, another robot's fleet path and ID are unknown here
    monkeypatch.setenv("HELLO_FLEET_PATH", "/home/hello/stretch_user")
    monkeypatch.setenv("HELLO_FLEET_ID", "stretch-se4-1234")
    text = _client_startup_errors(StretchBodyClient(ip_address="192.0.2.1"))  # TEST-NET, never local
    assert "On the remote robot, in ${HELLO_FLEET_PATH}/${HELLO_FLEET_ID}/stretch_user_params.yaml" in text
    assert "stretch-se4-1234" not in text


def test_remote_failure_keeps_fleet_variables_when_not_on_a_robot(monkeypatch):
    monkeypatch.delenv("HELLO_FLEET_PATH", raising=False)
    monkeypatch.delenv("HELLO_FLEET_ID", raising=False)
    text = _client_startup_errors(StretchBodyClient(ip_address="127.0.0.1"))
    assert "${HELLO_FLEET_PATH}/${HELLO_FLEET_ID}/stretch_user_params.yaml" in text


# ---------------------------------------------------------------------------------------------
# Network authentication (CURVE)

from stretch4_body.core import server_auth


@pytest.fixture
def auth_keys(tmp_path):
    """A robot key folder with one authorized client, and that client's folder with the robot pinned."""
    robot_dir = tmp_path / "robot_auth"
    client_dir = tmp_path / "client_auth"
    server_key = server_auth.generate_server_keypair(robot_dir)
    client_key = server_auth.generate_client_keypair(client_dir)
    server_auth.authorize_client("laptop", client_key, robot_dir)
    server_auth.trust_server("127.0.0.1", server_key, client_dir)
    return robot_dir, client_dir


def _serve(server, stop_event, cmds):
    while not stop_event.is_set():
        server.dispatch_admin_messages(lambda m: None)
        server.dispatch_command_messages(lambda c: cmds.append(c), is_routine_active=False)
        server.publish_status({'ok': True})
        time.sleep(0.005)


@pytest.fixture
def auth_server(auth_keys):
    robot_dir, _ = auth_keys
    server = StretchBodyServer(enable_network_access="127.0.0.1", enable_network_auth=True, auth_dir=robot_dir)
    assert server.startup() is True
    stop_event = threading.Event()
    cmds = []
    t = threading.Thread(target=_serve, args=(server, stop_event, cmds), daemon=True)
    t.start()
    yield server, cmds
    stop_event.set()
    t.join(timeout=1.0)
    server.stop()


def _remote_connects(client_dir, monkeypatch, with_error=False):
    monkeypatch.setattr(StretchBodyServer, "is_server_owned_by_current_user", staticmethod(lambda: True))
    client = StretchBodyClient(ip_address="127.0.0.1", auth_dir=client_dir)
    try:
        ok = client.startup(verbose=False)
        return (ok, client.connection_error) if with_error else ok
    finally:
        client.stop()


class _ServerWarnings:
    """Collects the server's warnings while the block runs."""
    def __enter__(self):
        self.handler = _ListHandler()
        self.handler.setLevel(logging.WARNING)
        logging.getLogger("stretch_body_server").addHandler(self.handler)
        return self

    def __exit__(self, *exc):
        logging.getLogger("stretch_body_server").removeHandler(self.handler)

    @property
    def text(self):
        return "\n".join(self.handler.messages)


def _run_server(server):
    """Start `server`'s dispatch loop in a thread. Returns a function that stops the loop and the server."""
    stop_event = threading.Event()
    t = threading.Thread(target=_serve, args=(server, stop_event, []), daemon=True)
    t.start()
    def stop():
        stop_event.set()
        t.join(timeout=1.0)
        server.stop()
    return stop


def test_auth_authorized_client_can_command_and_read_status(auth_server, auth_keys, monkeypatch):
    server, cmds = auth_server
    _, client_dir = auth_keys
    client = StretchBodyClient(ip_address="127.0.0.1", auth_dir=client_dir)
    assert client.startup() is True
    try:
        deadline = time.time() + 2.0
        status = None
        while time.time() < deadline and (not cmds or status is None):
            client._do_send_cmd({'lift': 1})
            status = status or client._do_recv_status()
            time.sleep(0.02)
        assert {'lift': 1} in cmds
        assert status == {'ok': True}
    finally:
        client.stop()


def test_auth_rejects_client_without_keys_and_says_why(auth_server, tmp_path, monkeypatch):
    with _ServerWarnings() as server_log:
        ok, why = _remote_connects(tmp_path / "empty", monkeypatch, with_error=True)
        time.sleep(0.1)  # let the server loop log it
    assert ok is False
    assert "requires authentication, but this machine has no server key pinned for '127.0.0.1'" in why
    # Whichever side notices the mismatch first hangs up, so the robot logs either reason
    assert ("connected without authentication, but enable_network_auth is on" in server_log.text
            or "dropped its connection during the handshake" in server_log.text)


def test_auth_rejects_unauthorized_client_key_and_says_why(auth_server, auth_keys, tmp_path, monkeypatch):
    robot_dir, _ = auth_keys
    other = tmp_path / "other"
    other_key = server_auth.generate_client_keypair(other).decode()
    server_auth.trust_server("127.0.0.1", server_auth.server_public_key(robot_dir), other)
    with _ServerWarnings() as server_log:
        ok, why = _remote_connects(other, monkeypatch, with_error=True)
    assert ok is False
    assert "refused this machine's key: it is not authorized" in why
    assert f"authorize <name_for_this_machine> '{other_key}'" in why
    assert "its key is not authorized on this robot" in server_log.text
    assert other_key in server_log.text
    # A client retrying every 100ms doesn't flood the log
    assert server_log.text.count("Refused remote client") == 1


def test_auth_rejects_impersonated_server(auth_keys, tmp_path, monkeypatch):
    # A different robot key on the listening address: the client's pinned key doesn't match.
    _, client_dir = auth_keys
    impostor_dir = tmp_path / "impostor"
    server_auth.generate_server_keypair(impostor_dir)
    server_auth.authorize_client("laptop", server_auth.client_public_key(client_dir), impostor_dir)
    server = StretchBodyServer(enable_network_access="127.0.0.1", enable_network_auth=True, auth_dir=impostor_dir)
    assert server.startup() is True
    stop = _run_server(server)
    try:
        with _ServerWarnings() as server_log:
            ok, why = _remote_connects(client_dir, monkeypatch, with_error=True)
    finally:
        stop()
    assert ok is False
    assert "Most likely, the server key pinned here for 127.0.0.1 does not match the robot's key" in why
    assert "could not decrypt its handshake" in server_log.text


def test_pinned_client_refuses_unauthenticated_server_and_says_why(auth_keys, monkeypatch):
    _, client_dir = auth_keys
    server = StretchBodyServer(enable_network_access="127.0.0.1")
    assert server.startup() is True
    stop = _run_server(server)
    try:
        with _ServerWarnings() as server_log:
            ok, why = _remote_connects(client_dir, monkeypatch, with_error=True)
            time.sleep(0.1)
    finally:
        stop()
    assert ok is False
    assert "does not require authentication (enable_network_auth is off on it)" in why
    assert "untrust 127.0.0.1" in why
    assert ("it requires authentication" in server_log.text
            or "dropped its connection during the handshake" in server_log.text)


def test_unreachable_server_is_not_blamed_on_auth(auth_keys):
    _, client_dir = auth_keys
    client = StretchBodyClient(ip_address="127.0.0.1", auth_dir=client_dir)
    assert client.startup(verbose=False) is False
    assert client.connection_error is None


def test_auth_keeps_local_ipc_clients_working(auth_server):
    client = StretchBodyClient()
    assert client.startup() is True
    client.stop()


def _client_with_unauthorized_key(robot_dir, tmp_path):
    """A client that knows the robot's real public key, but whose own key isn't authorized."""
    d = tmp_path / "intruder"
    server_auth.generate_client_keypair(d)
    server_auth.trust_server("127.0.0.1", server_auth.server_public_key(robot_dir), d)
    return d


def test_auth_refuses_everyone_when_authenticator_is_not_running(auth_server, auth_keys, tmp_path, monkeypatch):
    # Layer 1: with no ZAP handler bound, libzmq would otherwise admit any client that knows
    # the robot's public key. ZAP_ENFORCE_DOMAIN makes it refuse instead.
    server, _ = auth_server
    robot_dir, client_dir = auth_keys
    server.auth.stop()
    assert _remote_connects(_client_with_unauthorized_key(robot_dir, tmp_path), monkeypatch) is False
    assert _remote_connects(client_dir, monkeypatch) is False
    local = StretchBodyClient()
    assert local.startup() is True
    local.stop()


def test_auth_refuses_everyone_while_server_loop_is_not_servicing_auth(auth_keys, monkeypatch):
    # Layer 2: the handler only answers from the server loop, so if the loop stops servicing it,
    # handshakes wait and nobody gets in, not even an authorized client.
    robot_dir, client_dir = auth_keys
    server = StretchBodyServer(enable_network_access="127.0.0.1", enable_network_auth=True, auth_dir=robot_dir)
    assert server.startup() is True
    stop_event = threading.Event()

    def echo_admin_without_auth():
        while not stop_event.is_set():
            if server.socket_admin.poll(5):
                server.socket_admin.send(server.socket_admin.recv())

    t = threading.Thread(target=echo_admin_without_auth, daemon=True)
    t.start()
    try:
        assert _remote_connects(client_dir, monkeypatch) is False
        local = StretchBodyClient()
        assert local.startup() is True
        local.stop()
    finally:
        stop_event.set()
        t.join(timeout=1.0)
        server.stop()


def test_auth_handler_error_denies_client(auth_server, auth_keys, monkeypatch):
    server, _ = auth_server
    _, client_dir = auth_keys
    monkeypatch.setattr(server.auth, "_clients", None)  # any lookup now raises
    assert _remote_connects(client_dir, monkeypatch) is False


def _server_startup_logs(server, expected=True):
    """Run server.startup() and return the warning and error text it logged."""
    handler = _ListHandler()
    handler.setLevel(logging.WARNING)
    logger = logging.getLogger("stretch_body_server")
    logger.addHandler(handler)
    try:
        assert server.startup() is expected
    finally:
        logger.removeHandler(handler)
        server.stop()
    return "\n".join(handler.messages)


def test_auth_without_server_key_fails_startup_with_instructions(tmp_path):
    server = StretchBodyServer(enable_network_access="127.0.0.1", enable_network_auth=True, auth_dir=tmp_path / "none")
    assert "server-init" in _server_startup_logs(server, expected=False)


def test_auth_ignored_when_network_access_disabled(tmp_path):
    server = StretchBodyServer(enable_network_access=None, enable_network_auth=True, auth_dir=tmp_path / "none")
    assert server.startup() is True
    assert server.auth is None
    server.stop()


@pytest.mark.parametrize("value", ["yes", None, 2])
def test_auth_rejects_invalid_flag(value):
    server = StretchBodyServer(enable_network_access="127.0.0.1", enable_network_auth=value)
    assert server.startup() is False
    server.stop()


def test_network_access_without_auth_warns_with_setup_instructions():
    text = _server_startup_logs(StretchBodyServer(enable_network_access="127.0.0.1"))
    assert "NOT SECURE" in text
    assert "stretch_body_server_auth server-init" in text
    assert "enable_network_auth: True" in text


def test_network_access_with_auth_does_not_warn(auth_keys):
    robot_dir, _ = auth_keys
    server = StretchBodyServer(enable_network_access="127.0.0.1", enable_network_auth=True, auth_dir=robot_dir)
    assert "NOT SECURE" not in _server_startup_logs(server)


def test_refusal_reason_is_logged_to_the_user(auth_server, tmp_path):
    text = _client_startup_errors(StretchBodyClient(ip_address="127.0.0.1", auth_dir=tmp_path / "none"))
    assert "Not able to connect to the Stretch Body Server at 127.0.0.1" in text
    assert "stretch_body_server_auth client-init" in text
