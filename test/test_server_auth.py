#!/usr/bin/env python3
"""Key management for Stretch Body Server network authentication."""

import os
import stat

import pytest
import zmq

from stretch4_body.core import server_auth as sa
from stretch4_body.tools import stretch_body_server_auth as tool


def _mode(path):
    return stat.S_IMODE(os.stat(path).st_mode)


def test_generated_secret_key_is_private_and_loadable(tmp_path):
    os.umask(0o022)
    key = sa.generate_server_keypair(tmp_path)
    assert _mode(tmp_path) == 0o700
    assert _mode(tmp_path / "server.key_secret") == 0o600
    assert sa.server_public_key(tmp_path) == key
    assert sa._load_keypair(tmp_path, "server")[0] == key


def test_keypair_is_not_overwritten_without_force(tmp_path):
    key = sa.generate_server_keypair(tmp_path)
    with pytest.raises(sa.AuthError):
        sa.generate_server_keypair(tmp_path)
    assert sa.server_public_key(tmp_path) == key
    assert sa.generate_server_keypair(tmp_path, overwrite=True) != key


def test_world_readable_secret_key_is_refused(tmp_path):
    sa.generate_client_keypair(tmp_path)
    sa.trust_server("10.0.0.5", zmq.curve_keypair()[0], tmp_path)
    os.chmod(tmp_path / "client.key_secret", 0o644)
    with pytest.raises(sa.AuthError, match="chmod 600"):
        sa.client_curve_keys("10.0.0.5", tmp_path)


def test_server_refuses_world_readable_secret_key(tmp_path):
    import logging
    sa.generate_server_keypair(tmp_path)
    os.chmod(tmp_path / "server.key_secret", 0o640)
    ctx = zmq.Context()
    try:
        with pytest.raises(sa.AuthError):
            sa.ServerAuth(ctx, logging.getLogger("t"), tmp_path).start()
    finally:
        ctx.destroy(0)


@pytest.mark.parametrize("key", ["", "short", "~" * 40, "a" * 41])
def test_invalid_public_keys_are_rejected(tmp_path, key):
    with pytest.raises(sa.AuthError):
        sa.authorize_client("laptop", key, tmp_path)


@pytest.mark.parametrize("name", ["../evil", "a/b", ".hidden", "", "x" * 65])
def test_invalid_client_names_are_rejected(tmp_path, name):
    with pytest.raises(sa.AuthError):
        sa.authorize_client(name, zmq.curve_keypair()[0], tmp_path)


@pytest.mark.parametrize("host", ["../x", "a/b", "..", ""])
def test_invalid_hosts_are_rejected(tmp_path, host):
    with pytest.raises(sa.AuthError):
        sa.trust_server(host, zmq.curve_keypair()[0], tmp_path)


def test_authorize_list_revoke(tmp_path):
    k1, k2 = zmq.curve_keypair()[0], zmq.curve_keypair()[0]
    sa.authorize_client("a", k1, tmp_path)
    sa.authorize_client("b", k2, tmp_path)
    assert sa.list_authorized_clients(tmp_path) == {"a": k1, "b": k2}
    with pytest.raises(sa.AuthError, match="already authorized"):
        sa.authorize_client("c", k1, tmp_path)
    assert sa.revoke_client("a", tmp_path) is True
    assert sa.revoke_client("a", tmp_path) is False
    assert sa.list_authorized_clients(tmp_path) == {"b": k2}


def test_repinning_a_different_server_key_needs_force(tmp_path):
    k1, k2 = zmq.curve_keypair()[0], zmq.curve_keypair()[0]
    sa.trust_server("192.168.1.5", k1, tmp_path)
    sa.trust_server("192.168.1.5", k1, tmp_path)  # same key is fine
    with pytest.raises(sa.AuthError, match="impersonating"):
        sa.trust_server("192.168.1.5", k2, tmp_path)
    sa.trust_server("192.168.1.5", k2, tmp_path, overwrite=True)
    assert sa.list_known_servers(tmp_path) == {"192.168.1.5": k2}


def test_client_keys_only_for_pinned_hosts(tmp_path):
    assert sa.client_curve_keys("192.168.1.5", tmp_path) is None
    server_key = zmq.curve_keypair()[0]
    sa.trust_server("192.168.1.5", server_key, tmp_path)
    with pytest.raises(sa.AuthError, match="client-init"):
        sa.client_curve_keys("192.168.1.5", tmp_path)
    client_key = sa.generate_client_keypair(tmp_path)
    pub, sec, srv = sa.client_curve_keys("192.168.1.5", tmp_path)
    assert (pub, srv) == (client_key, server_key) and len(sec) == 40
    assert sa.client_curve_keys("192.168.1.6", tmp_path) is None


def test_cli_end_to_end(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(sa, "default_auth_dir", lambda: tmp_path)
    assert tool.main(["server-init"]) == 0
    assert tool.main(["server-init"]) == 1
    capsys.readouterr()
    assert tool.main(["server-key"]) == 0
    server_key = capsys.readouterr().out.strip()
    assert tool.main(["client-init", "--name", "laptop"]) == 0
    client_key = sa.client_public_key(tmp_path).decode()
    assert tool.main(["authorize", "laptop", client_key]) == 0
    assert tool.main(["trust", "10.0.0.5", server_key]) == 0
    capsys.readouterr()
    assert tool.main(["list"]) == 0
    out = capsys.readouterr().out
    assert "laptop" in out and "10.0.0.5" in out and server_key in out
    assert tool.main(["revoke", "laptop"]) == 0
    assert tool.main(["revoke", "laptop"]) == 1
    assert tool.main(["untrust", "10.0.0.5"]) == 0
    assert tool.main(["authorize", "x", "not-a-key"]) == 1


def test_log_throttle_lets_each_message_through_once_per_period():
    t = sa.LogThrottle(period_s=60)
    assert t.allow("a") is True
    assert t.allow("a") is False
    assert t.allow("b") is True


@pytest.mark.parametrize("curve", [False, True])
def test_probe_reads_the_mechanism_the_server_requires(curve):
    ctx = zmq.Context()
    try:
        sock = ctx.socket(zmq.REP)
        sock.linger = 0
        if curve:
            pub, sec = zmq.curve_keypair()
            sock.curve_secretkey, sock.curve_publickey, sock.curve_server = sec, pub, True
        port = sock.bind_to_random_port("tcp://127.0.0.1")
        assert sa.probe_server_mechanism(f"tcp://127.0.0.1:{port}") == (b"CURVE" if curve else b"NULL")
    finally:
        ctx.destroy(0)


def test_probe_of_nothing_listening_is_none():
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    assert sa.probe_server_mechanism(f"tcp://127.0.0.1:{port}") is None


@pytest.mark.parametrize("used_auth,mechanism,expected", [
    (True, b"NULL", "does not require authentication"),
    (False, b"CURVE", "requires authentication, but this machine has no server key pinned"),
    (True, b"CURVE", "does not match the robot's key"),
])
def test_probe_result_decides_the_reason_even_if_the_event_was_unspecific(used_auth, mechanism, expected):
    # A lost race leaves the client with only NO_DETAIL; the probed mechanism still gives the real reason.
    events = [(zmq.EVENT_CONNECTED, 0, "tcp://h:1"), (zmq.EVENT_HANDSHAKE_FAILED_NO_DETAIL, 32, "tcp://h:1")]
    assert expected in sa.explain_client_refusal(events, "h", used_auth, server_mechanism=mechanism)
