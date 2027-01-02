"""The `SensorClient` side of the connection to the Stretch Body Server's sensor process.

The client asks for each set of frames, rather than the server publishing them. So at most one set per
group is ever in flight, and a slow network lowers the frame rate instead of building up a delay.
"""
import logging
import os
import queue
import socket as net
import sys
import threading
import time
import uuid
from dataclasses import dataclass, field

import numpy as np
import zmq

from stretch4_body.core import client_server
from stretch4_body.subsystem.sensors.errors import SensorConnectionError, SensorError, SensorTimeoutError
from stretch4_body.subsystem.sensors.streams import StreamSpec
from stretch4_body.subsystem.sensors.wire import pack, unpack

logger = logging.getLogger(__name__)

PROTOCOL_VERSION = 4
"""Raise it whenever the client and server would misunderstand each other, e.g. when `StreamSpec.key` changes."""

LEASE_TTL_S = 10.0
"""The server closes a client's sensors if it has not heard from it for this long."""
KEEPALIVE_S = 2.0
SERVER_SILENCE_S = 5.0
"""The server reports at least once a second while it works on a request, so this long means it is gone."""
READ_AHEAD_S = 1.0
"""Keep fetching newer sets in the background for this long after the last `next()`."""
RELEASE_TIMEOUT_S = 30.0
"""Closing a Luxonis camera can take several seconds, and there are two."""


def client_details() -> dict:
    """Who a client is, so that the Stretch Body Server's status can say which programs use the sensors."""
    program = os.path.basename(sys.argv[0]) if sys.argv and sys.argv[0] not in ("", "-c") else "python"
    if program == "__main__.py":  # Run with `python -m package`.
        program = os.path.basename(os.path.dirname(sys.argv[0]))
    return {"program": program, "pid": os.getpid(), "host": net.gethostname()}


@dataclass
class ReceivedBundle:
    """A `hub.Bundle` on the client's side."""

    timestamp: float
    payloads: dict[str, dict]
    timestamps: dict[str, float]
    joint_states: dict
    robot_id: str | None
    cursor: dict[str, float]

    def prepend_imu_history(self, dropped: "ReceivedBundle"):
        """Keeps the IMU readings of a set that this one replaces before anyone used it."""
        for key, payload in self.payloads.items():
            earlier = dropped.payloads.get(key)
            if payload["kind"] == "imu" and earlier is not None:
                for name in ("timestamps", "linear_acceleration", "angular_velocity", "orientation"):
                    payload[name] = np.concatenate([earlier[name], payload[name]])


@dataclass
class _Group:
    specs: list[StreamSpec] = field(default_factory=list)
    timeout: float = 10.0
    cursor: dict[str, float] = field(default_factory=dict)
    """The frames of the newest set received, so the next request gets newer ones."""
    newest: ReceivedBundle | None = None
    """The newest set received that has not been handed out yet."""
    error: Exception | None = None
    request_id: int | None = None
    last_heard: float = 0.0
    waiting: int = 0
    last_wanted: float = 0.0

    def is_wanted(self) -> bool:
        return self.waiting > 0 or time.monotonic() - self.last_wanted < READ_AHEAD_S


class ServerConnection:
    """Fetches sets of frames on a background thread, keeping only the newest of each group.

    Fetching while the user's code works on the previous set hides the transfer time, and replacing
    sets that were not picked up yet means slow code still gets recent data.
    """

    def __init__(self, owner: str, ip_address: str | None):
        self._owner = owner
        self._ip_address = ip_address
        self._details = client_details()
        if ip_address is None:
            self._address = f"ipc://{client_server.PORT_SENSORS}"
        else:
            self._address = f"tcp://{ip_address}:{client_server.TCP_PORT_SENSORS}"
        self._updated = threading.Condition()
        self._groups: dict[int, _Group] = {}
        self._specs: list[StreamSpec] = []
        self._wake = queue.SimpleQueue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="SensorClient", daemon=True)
        self._thread.start()

    def set_streams(self, specs: list[StreamSpec]):
        # May run during garbage collection in any thread, so it must not wait for a lock.
        self._specs = specs
        self._wake.put(None)

    def next_bundle(self, group_id: int, specs: list[StreamSpec], after: dict[str, float], timeout: float,
                    block: bool = True) -> ReceivedBundle | None:
        """The newest set that was not handed out yet. With `block=False`, None if there is none right now."""
        keys = {spec.key for spec in specs}
        with self._updated:
            group = self._groups.setdefault(group_id, _Group())
            if not group.is_wanted():
                # Nothing has been fetching newer sets, so start over from the last one that was handed out.
                group.cursor, group.newest, group.request_id = after, None, None
            group.specs, group.timeout = specs, timeout
            group.waiting += 1
            if not block and group.error is not None:
                error, group.error = group.error, None
                group.waiting -= 1
                raise error
            group.error = None
            self._wake.put(None)
            try:
                while True:
                    if self._stop.is_set():
                        raise SensorError("The sensors were stopped.")
                    if group.error is not None:
                        raise group.error
                    # A set requested before a stream was added does not have it.
                    if group.newest is not None and keys <= group.newest.payloads.keys():
                        bundle, group.newest = group.newest, None
                        return bundle
                    if not block:
                        return None
                    self._updated.wait(timeout=0.5)
            finally:
                group.waiting -= 1
                group.last_wanted = time.monotonic()

    def stop(self):
        self._stop.set()
        self._wake.put(None)
        self._thread.join(timeout=2.0)
        with self._updated:
            self._updated.notify_all()

    # ------------------------------------------------------ background thread

    def _run(self):
        context = zmq.Context()
        socket = self._connect(context)
        next_request_id = 0
        last_keepalive = 0.0
        try:
            while not self._stop.is_set():
                with self._updated:
                    now = time.monotonic()
                    self._groups = {group_id: group for group_id, group in self._groups.items()
                                    if group.is_wanted() or group.request_id is not None}
                    for group in self._groups.values():
                        is_open = set(group.specs) <= set(self._specs)
                        if group.request_id is None and group.error is None and group.is_wanted() and is_open:
                            next_request_id += 1
                            group.request_id, group.last_heard = next_request_id, now
                            self._send(socket, "next", id=next_request_id, after=group.cursor,
                                       timeout_s=group.timeout, is_over_network=self._ip_address is not None,
                                       specs=[spec.to_dict() for spec in group.specs])
                    in_flight = any(group.request_id is not None for group in self._groups.values())

                if now - last_keepalive > KEEPALIVE_S or not self._wake.empty():
                    last_keepalive = now
                    while not self._wake.empty():
                        self._wake.get()
                    self._send(socket, "lease")

                if not in_flight:
                    try:
                        self._wake.get(timeout=KEEPALIVE_S)
                        self._wake.put(None)  # Leave it for the check above, which renews the lease.
                    except queue.Empty:
                        pass
                    continue
                if socket.poll(20):
                    self._handle_reply(unpack(socket.recv_multipart(copy=False)))
                elif self._fail_if_server_is_silent():
                    # Drops requests still queued for a server that is not there.
                    socket.close(linger=0)
                    socket = self._connect(context)
            self._specs = []
            self._send(socket, "lease")
        except Exception as error:
            logger.exception("Lost the connection to the sensor server.")
            with self._updated:
                for group in self._groups.values():
                    group.error = SensorConnectionError(f"Lost the connection to {self._address}: {error}")
                self._updated.notify_all()
        finally:
            context.destroy(linger=200)

    def _connect(self, context: zmq.Context) -> zmq.Socket:
        socket = context.socket(zmq.DEALER)
        socket.connect(self._address)
        return socket

    def _send(self, socket: zmq.Socket, kind: str, **fields):
        socket.send_multipart(pack({
            "version": PROTOCOL_VERSION, "kind": kind, "owner": self._owner, "client": self._details,
            "streams": [spec.to_dict() for spec in self._specs], **fields}))

    def _handle_reply(self, reply: dict):
        with self._updated:
            group = next((g for g in self._groups.values() if g.request_id == reply["id"]), None)
            if group is None:
                return  # The answer to a request that was given up on.
            group.last_heard = time.monotonic()
            if reply["kind"] == "working":
                return
            group.request_id = None
            if reply["kind"] == "error":
                error_type = SensorTimeoutError if reply["is_timeout"] else SensorError
                group.error = error_type(reply["message"])
            else:
                received = ReceivedBundle(**reply["bundle"])
                if group.newest is not None:
                    received.prepend_imu_history(group.newest)
                group.newest = received
                group.cursor = group.newest.cursor
            self._updated.notify_all()

    def _fail_if_server_is_silent(self) -> bool:
        failed = False
        with self._updated:
            for group in self._groups.values():
                if group.request_id is not None and time.monotonic() - group.last_heard > SERVER_SILENCE_S:
                    group.request_id = None
                    if self._ip_address is None:
                        advice = "Check that it is running with `stretch_body_server --status`."
                    else:
                        advice = ("On that robot, check that stretch_body_server is running, that "
                                  "robot.server.enable_network_access is set, and that its stretch4_body is up to date.")
                    group.error = SensorConnectionError(
                        f"No answer about sensors from the Stretch Body Server at {self._address}. {advice}")
                    failed = True
            if failed:
                self._updated.notify_all()
        return failed


class SensorStatusQuery:
    """Asks the sensor server which devices are open and which clients use them, or to release the ones no client
    uses. Not thread safe.

    The Stretch Body Server uses it to put that in `status['server']['sensors']`.
    """

    def __init__(self, ip_address: str | None = None):
        if ip_address is None:
            self._address = f"ipc://{client_server.PORT_SENSORS}"
        else:
            self._address = f"tcp://{ip_address}:{client_server.TCP_PORT_SENSORS}"
        self._owner = f"status-{uuid.uuid4().hex}"
        self._context = zmq.Context()
        self._socket: zmq.Socket | None = None
        self._request_id = 0

    def fetch(self, timeout_s: float = 1.0) -> dict | None:
        """The server's answer, as `SensorServer.status()` gives it, or None if it did not answer in time."""
        reply = self._request("status", timeout_s)
        return reply.get("status") if reply is not None and reply.get("kind") == "status" else None

    def release(self, timeout_s: float = RELEASE_TIMEOUT_S) -> dict | None:
        """Closes the open devices that no client uses, right away. See `SensorHub.release()`.

        Returns `{"released": [device, ...], "in_use": {device: [program, ...]}}`, or `{"error": message}`, or None if
        the server did not answer in time.
        """
        reply = self._request("release", timeout_s)
        if reply is None:
            return None
        if reply.get("kind") == "released":
            return {"released": list(reply["released"]), "in_use": dict(reply["in_use"])}
        return {"error": str(reply.get("message", reply))}

    def _request(self, kind: str, timeout_s: float) -> dict | None:
        """Sends a request, and returns the server's answer, or None if it did not answer in time."""
        if self._socket is None:
            self._socket = self._context.socket(zmq.DEALER)
            self._socket.connect(self._address)
        self._request_id += 1
        self._socket.send_multipart(pack({
            "version": PROTOCOL_VERSION, "kind": kind, "owner": self._owner, "streams": [],
            "id": self._request_id}))
        deadline = time.monotonic() + timeout_s
        while (remaining_s := deadline - time.monotonic()) > 0 and self._socket.poll(remaining_s * 1000):
            reply = unpack(self._socket.recv_multipart())
            # Not a late answer to an earlier request, nor word that the server is still working on this one.
            if reply.get("id") == self._request_id and reply.get("kind") != "working":
                return reply
        # Drops the request, so a server that comes back does not answer it to a later one.
        self._socket.close(linger=0)
        self._socket = None
        return None

    def close(self):
        self._context.destroy(linger=0)
