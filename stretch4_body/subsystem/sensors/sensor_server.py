"""Serves the robot's sensors to `SensorClient`s. It is part of the Stretch Body Server.

It runs in a process of its own, so that working on images cannot hold up the server's control loop.
"""
import argparse
import logging
import logging.config
import os
import signal
import subprocess
import sys
import threading
import time
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor

import zmq

from stretch4_body.core import client_server
from stretch4_body.subsystem.sensors.errors import SensorTimeoutError
from stretch4_body.subsystem.sensors.hub import IDLE_CLOSE_S, SensorHub
from stretch4_body.subsystem.sensors.payloads import compress_for_network
from stretch4_body.subsystem.sensors.server_connection import LEASE_TTL_S, PROTOCOL_VERSION, SensorStatusQuery
from stretch4_body.subsystem.sensors.streams import StreamSpec, device_of
from stretch4_body.subsystem.sensors.wire import pack, unpack

logger = logging.getLogger(__name__)

PROGRESS_PERIOD_S = 1.0
MAX_TIMEOUT_S = 60.0
"""Bounds how long one request can keep a worker busy."""
RESTART_DELAY_S = 5.0
STATUS_PERIOD_S = 1.0
"""How often the Stretch Body Server asks the sensor process for its status."""
STATUS_TIMEOUT_S = 1.0
NOT_RESPONDING = {"responding": False, "num_clients": 0, "devices": {}, "clients": {}}
"""The status of a sensor process that is not running, or did not answer."""
NICENESS = 10
"""Lowers the priority of the sensor process, so the control loop gets the CPU first."""


class SensorServer:
    """Answers requests for synchronized frames. Sensors stay off until a client asks for them.

    Programs on this machine can always connect. `host` also lets in other computers. It is the address to
    listen on, as in `robot.server.enable_network_access`.
    """

    def __init__(self, host: str | None = None, hub: SensorHub | None = None, idle_close_s: float = IDLE_CLOSE_S):
        """`idle_close_s` is how long a sensor stays open after its last stream closes. Ignored when `hub` is given."""
        self._hub = hub if hub is not None else SensorHub(idle_close_s=idle_close_s)
        self._stop = threading.Event()
        self._workers = ThreadPoolExecutor(max_workers=16, thread_name_prefix="SensorRequest")
        self._in_flight: dict[tuple[bytes, int], None] = {}
        self._clients: dict[str, float] = {}
        """When each client that has streams was last heard from, by owner."""
        self._client_streams: dict[str, tuple[list[StreamSpec], dict]] = {}
        """The streams each client in `_clients` asked for last, and the `client_details()` it sent."""

        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.ROUTER)
        self._socket.bind(f"ipc://{client_server.PORT_SENSORS}")
        if host is not None:
            self._socket.bind(f"tcp://{host}:{client_server.TCP_PORT_SENSORS}")
        # ZMQ sockets belong to one thread, so workers hand their replies to the thread running serve_forever().
        self._replies = self._context.socket(zmq.PULL)
        self._replies.bind("inproc://replies")
        self._reply_sender = self._context.socket(zmq.PUSH)
        self._reply_sender.connect("inproc://replies")
        self._reply_lock = threading.Lock()

    def serve_forever(self):
        poller = zmq.Poller()
        poller.register(self._socket, zmq.POLLIN)
        poller.register(self._replies, zmq.POLLIN)
        last_progress = time.monotonic()
        try:
            while not self._stop.is_set():
                ready = dict(poller.poll(200))
                if self._socket in ready:
                    identity, *frames = self._socket.recv_multipart()
                    self._handle(identity, frames)
                if self._replies in ready:
                    identity, request_id, *frames = self._replies.recv_multipart(copy=False)
                    self._in_flight.pop((identity.bytes, int(request_id.bytes)), None)
                    self._socket.send_multipart([identity, *frames], copy=False)
                if time.monotonic() - last_progress > PROGRESS_PERIOD_S:
                    last_progress = time.monotonic()
                    for identity, request_id in self._in_flight:
                        self._socket.send_multipart([identity, *pack({"kind": "working", "id": request_id})])
                    self._forget_silent_clients()
        finally:
            self._hub.stop()
            self._workers.shutdown(wait=True)
            self._context.destroy(linger=0)

    def stop(self):
        """Ends `serve_forever()`. Safe to call from another thread or a signal handler."""
        self._stop.set()

    def _handle(self, identity: bytes, frames: list[bytes]):
        request_id = 0
        try:
            request = unpack(frames)
            request_id = int(request.get("id", 0))
            if request["version"] != PROTOCOL_VERSION:
                raise ValueError("The client and this robot have different versions of stretch4_body. Update both.")
            owner = str(request["owner"])
            streams = [StreamSpec.from_dict(spec) for spec in request["streams"]]
            details = _client_details(request.get("client"))
            if streams and owner not in self._clients:
                logger.info(f"Client {owner[:8]} ({details['program']}, pid {details['pid']} on {details['host']}) connected.")
            self._hub.set_lease(owner, streams, ttl_s=LEASE_TTL_S)
            if streams:
                self._clients[owner] = time.monotonic()
            if owner in self._clients:
                self._client_streams[owner] = (streams, details)
            if request["kind"] == "status":
                self._socket.send_multipart([identity, *pack({"kind": "status", "id": request_id, "status": self.status()})])
            elif request["kind"] == "release":
                # Closing a camera can take seconds, so it is not done on this thread, which serves every client.
                self._in_flight[(identity, request_id)] = None
                self._workers.submit(self._release, identity, request_id)
            elif request["kind"] == "next":
                specs = [StreamSpec.from_dict(spec) for spec in request["specs"]]
                after = {str(channel): float(timestamp) for channel, timestamp in request["after"].items()}
                timeout_s = min(float(request["timeout_s"]), MAX_TIMEOUT_S)
                self._in_flight[(identity, request_id)] = None
                self._workers.submit(self._answer, identity, request_id, specs, after, timeout_s,
                                     bool(request["is_over_network"]))
        except Exception as error:
            logger.warning(f"Ignored a bad request: {error!r}")
            self._socket.send_multipart([identity, *pack(_error_reply(request_id, error))])

    def status(self) -> dict:
        """What the Stretch Body Server reports in `status['server']['sensors']`.

        `devices` is `SensorHub.device_status()`. `clients` has every program with streams open, by the start of
        its id, with the program's name, its process id and the computer it runs on, and its streams.
        """
        clients = {}
        for owner in self._clients:
            streams, details = self._client_streams.get(owner, ([], {}))
            if streams:
                clients[owner[:8]] = {**details, "streams": ", ".join(dict.fromkeys(_describe(spec) for spec in streams))}
        return {"responding": True, "num_clients": len(clients), "devices": self._hub.device_status(),
                "clients": clients}

    def _answer(self, identity: bytes, request_id: int, specs: list[StreamSpec], after: dict[str, float],
                timeout_s: float, is_over_network: bool):
        try:
            bundle = dict(vars(self._hub.next_bundle(specs, after, timeout_s)))
            if is_over_network:
                bundle["payloads"] = {key: compress_for_network(payload) for key, payload in bundle["payloads"].items()}
            frames = pack({"kind": "bundle", "id": request_id, "bundle": bundle})
        except Exception as error:
            if not self._stop.is_set():
                logger.warning(f"Could not answer a request for {', '.join(spec.name for spec in specs)}: {error}")
            frames = pack(_error_reply(request_id, error))
        with self._reply_lock:
            self._reply_sender.send_multipart([identity, str(request_id).encode(), *frames], copy=False)

    def _release(self, identity: bytes, request_id: int):
        """Answers a request to release the sensors. See `SensorHub.release()`. `in_use` says which programs
        use each device that was left open, as `name (pid N on host)`."""
        try:
            released, in_use = self._hub.release()
            programs = defaultdict(list)
            for streams, details in list(self._client_streams.values()):
                for device in sorted({device_of(channel) for spec in streams for channel in spec.channels}):
                    programs[device].append(f"{details['program']} (pid {details['pid']} on {details['host']})")
            frames = pack({"kind": "released", "id": request_id, "released": released,
                           "in_use": {device: programs[device] for device in in_use}})
        except Exception as error:
            logger.warning(f"Could not release the sensors: {error}")
            frames = pack(_error_reply(request_id, error))
        with self._reply_lock:
            self._reply_sender.send_multipart([identity, str(request_id).encode(), *frames], copy=False)

    def _forget_silent_clients(self):
        for owner, last_heard in list(self._clients.items()):
            if time.monotonic() - last_heard > LEASE_TTL_S:
                logger.info(f"Client {owner[:8]} disconnected.")
                del self._clients[owner]
                self._client_streams.pop(owner, None)
        if not self._clients:
            self._hub.rest()


def _client_details(details) -> dict:
    """The `client_details()` a client sent, checked, since it may come from another computer."""
    try:
        return {"program": str(details["program"])[:64], "pid": int(details["pid"]), "host": str(details["host"])[:64]}
    except (KeyError, TypeError, ValueError):
        return {"program": "unknown", "pid": -1, "host": "unknown"}  # A client from before these were sent.


def _describe(spec: StreamSpec) -> str:
    """A stream as the status lists it: its name, `_compressed` if it wants JPEG, and the lidars a head RGB-D stream
    uses if not both."""
    name = f"{spec.name}_compressed" if spec.is_compressed else spec.name
    if spec.lidars and len(spec.lidars) < 2:
        return f"{name} ({spec.lidars[0]} lidar)"
    return name


def _error_reply(request_id: int, error: Exception) -> dict:
    return {"kind": "error", "id": request_id, "message": str(error), "is_timeout": isinstance(error, SensorTimeoutError)}


class SensorServerProcess:
    """Runs a `SensorServer` in a process of its own, and restarts it if it crashes."""

    def __init__(self, host: str | None):
        self._host = host
        self._stopping = threading.Event()
        self._process: subprocess.Popen | None = None
        self._supervisor: threading.Thread | None = None
        self._stop_polling = threading.Event()
        self.status: dict = NOT_RESPONDING
        """The sensor process's latest `SensorServer.status()`, refreshed every `STATUS_PERIOD_S`."""

    @property
    def pid(self) -> int | None:
        return self._process.pid if self._process is not None else None

    def start(self):
        self._stopping.clear()
        self._launch()
        self._supervisor = threading.Thread(target=self._supervise, name="SensorServerSupervisor", daemon=True)
        self._supervisor.start()
        self._stop_polling = threading.Event()  # Its own, so a poller that has not noticed a stop() yet still ends.
        threading.Thread(target=self._poll_status, args=(self._stop_polling,), name="SensorServerStatus",
                         daemon=True).start()

    def stop(self):
        self._stopping.set()
        self._stop_polling.set()
        self.status = NOT_RESPONDING
        if self._process is None:
            return
        self._process.terminate()
        try:
            self._process.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()
        self._process = None

    def _launch(self):
        # A fresh interpreter rather than a fork, which would inherit the body server's sockets and file locks
        # and keep them busy after the body server is gone.
        command = [sys.executable, "-m", "stretch4_body.subsystem.sensors.sensor_server",
                   "--log_level", logging.getLevelName(logging.getLogger().level)]
        if self._host is not None:
            command += ["--host", self._host.strip()]
        self._process = subprocess.Popen(command)

    def _poll_status(self, stop: threading.Event):
        query = SensorStatusQuery()
        try:
            while not stop.wait(STATUS_PERIOD_S):
                try:
                    status = query.fetch(STATUS_TIMEOUT_S)
                except Exception as error:
                    logger.debug(f"Could not get the sensor process's status: {error!r}")
                    status = None
                if not stop.is_set():
                    self.status = status if status is not None else NOT_RESPONDING
        finally:
            query.close()

    def _supervise(self):
        process = self._process
        while process is not None:
            code = process.wait()
            if self._stopping.is_set():
                return
            logger.error(f"The sensor process exited with code {code}. Restarting it in {RESTART_DELAY_S:.0f} s.")
            if self._stopping.wait(RESTART_DELAY_S):
                return
            self._launch()
            process = self._process


def _stop_when_orphaned(server: SensorServer, parent_pid: int):
    """Frees the sensors if the body server was killed without the chance to stop this process."""
    while os.getppid() == parent_pid:
        time.sleep(1.0)
    logger.warning("The Stretch Body Server is gone. Stopping the sensors.")
    server.stop()


def main():
    parser = argparse.ArgumentParser(description="The Stretch Body Server's sensor process. stretch_body_server starts this.")
    parser.add_argument("--host", default=None)
    parser.add_argument("--log_level", default="INFO")
    args = parser.parse_args()

    from stretch4_body.core.robot_params import RobotParams

    parent_pid = os.getppid()
    os.nice(NICENESS)
    robot_params = RobotParams.get_params()[1]
    logging.config.dictConfig(robot_params["logging"])
    logging.getLogger().setLevel(args.log_level)

    idle_close_s = float(robot_params["robot"]["server"].get("sensor_idle_close_s", IDLE_CLOSE_S))
    server = SensorServer(host=args.host, idle_close_s=idle_close_s)
    signal.signal(signal.SIGTERM, lambda *_: server.stop())
    # On Ctrl+C, the body server decides when this stops. Not SIG_IGN, which ROS 2 nodes launched from here would inherit.
    signal.signal(signal.SIGINT, lambda *_: None)
    threading.Thread(target=_stop_when_orphaned, args=(server, parent_pid), daemon=True).start()
    logger.info("The sensors are available. They stay off until a client asks for them.")
    server.serve_forever()


if __name__ == "__main__":
    main()
