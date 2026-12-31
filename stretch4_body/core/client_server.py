#!/usr/bin/env python3

import json
import logging
import os
from pathlib import Path
import psutil
import socket
import uuid
import zmq
import time
import functools
from stretch4_body.utils.file_access_utils import get_file_owner, is_file_owned_by_current_user, acquire_lock_if_available, setup_shared_directory, is_user_in_group
from stretch4_body.core import server_auth

SERVER_ZMQ_SOCKET_DIR = "/tmp/stretch_zmq"

PORT_ADMIN = f"{SERVER_ZMQ_SOCKET_DIR}/port_admin"
PORT_COMMAND = f"{SERVER_ZMQ_SOCKET_DIR}/port_command"
PORT_STATUS = f"{SERVER_ZMQ_SOCKET_DIR}/port_status"

# Admin query answered with a JSON map of the server's board firmware. Servers that
# predate it echo the request back unchanged.
ADMIN_FIRMWARE_INFO = b"firmware_info"
# Admin query answered with the JSON version_info.get_version_info() of the running server.
# Servers that predate it echo the request back unchanged.
ADMIN_VERSION_INFO = b"version_info"
LEASE_TIMEOUT = 1.1 # Writers at >=1hz (0.909hz actually) keep control
RUNSTOP_TRIGGERED_ACK = b"runstop_triggered" # Admin answer to b"trigger_runstop" when the server triggered the run-stop


class NotConnectedError(Exception):
    """Exception raised when an operation is attempted without a connection."""
    def __init__(self, class_name):
        self.message = f"{class_name} object is not connected to the Stretch Body Server. Call `.startup()` first. If you used `robot_client.stop()`, you need to call `.startup()` again. If you are trying to stop robot motion, use `hard_stop()` or `set_velocity(0)`, instead of `stop()`. `stop()` disconnects the client from the Stretch Body Server."
        super().__init__(self.message)

def require_connection(function):
    @functools.wraps(function)
    def wrapper_function(self, *args, **kwargs):
        if not self.connected:
            raise NotConnectedError(self.__class__.__name__)

        return function(self, *args, **kwargs)
    return wrapper_function


class StretchBodyServer:
    def __init__(self, enable_network_access=None, enable_network_auth=False, auth_dir=None):
        """
        Parameters
        ----------
        enable_network_access : str | None, optional
            The address to also bind the admin/command/status TCP sockets to, so remote
            clients can connect. None binds only the local IPC sockets. "*" listens on all
            network interfaces. An IP address (e.g. "192.168.1.20") listens only on the
            interface that has that address. By default None.
        enable_network_auth : bool, optional
            If True, the TCP sockets require CURVE authentication and encryption: only clients
            whose public key is authorized on this robot can connect. The local IPC sockets are
            unaffected. Has no effect while network access is disabled. By default False.
        auth_dir : str | Path | None, optional
            Folder holding the server keypair and authorized client keys. None uses
            ~/.config/stretch4_body/server_auth. By default None.
        """
        self.enable_network_access = enable_network_access
        self.enable_network_auth = enable_network_auth
        self.auth_dir = auth_dir
        self.auth = None
        self._handshake_monitors = [] # one per socket with a TCP endpoint, to log why remote clients are refused
        self._refusal_log_throttle = server_auth.LogThrottle()
        self._last_specific_refusal = -1e9
        self.lease_holder_priority = None
        self.lease_holder_id = None
        self.lease_expiry = 0.0
        self.last_cmd_seq = None
        self.logger = logging.getLogger(name='stretch_body_server')

        self.context=None
        self.socket_cmd=None
        self.socket_admin=None
        self.socket_status=None

    def startup(self):
        if not is_user_in_group('users'):
            self.logger.error("Cannot start Stretch Body Server: User is not a member of the 'users' group. The user should be a member of the 'users' group for locks to work properly.")
            return False

        bind_host = self.enable_network_access
        if bind_host is not None and (not isinstance(bind_host, str) or not bind_host.strip()):
            self.logger.error(f"Cannot start Stretch Body Server: robot.server.enable_network_access must be None, '*', or an IP address of this machine, got {bind_host!r}.")
            return False
        if bind_host is not None:
            bind_host = bind_host.strip()
        if self.enable_network_auth not in (True, False): # also accepts 1/0, as other params do
            self.logger.error(f"Cannot start Stretch Body Server: robot.server.enable_network_auth must be True or False, got {self.enable_network_auth!r}.")
            return False
        use_auth = bind_host is not None and bool(self.enable_network_auth)

        try:
            for file in [PORT_ADMIN, PORT_COMMAND, PORT_STATUS]:
                file = f"{file}_lock"
                setup_shared_directory(Path(file).parent)

                if not acquire_lock_if_available(file, remove_if_exists_and_unused=True):
                    raise RuntimeError("ZMQ socket file is in use.")

            self.context = zmq.Context()

            # The authenticator must be bound before any CURVE endpoint. See ServerAuth for how
            # connections stay refused whenever it isn't answering.
            if use_auth:
                self.auth = server_auth.ServerAuth(self.context, self.logger, self.auth_dir)
                self.auth.start()

            # Setup status publishing
            self.socket_status = self.context.socket(zmq.PUB)
            self.socket_status.setsockopt(zmq.SNDHWM, 1)
            self.socket_status.setsockopt(zmq.CONFLATE, 1)
            self.socket_status.bind(f"ipc://{PORT_STATUS}")
            if bind_host is not None:
                self._bind_tcp(self.socket_status, bind_host, 23116)
            self.logger.info(f'Starting Stretch Body Server Status publishing on port: {PORT_STATUS}')

            # Setup admin connection
            self.socket_admin = self.context.socket(zmq.REP)
            self.socket_admin.bind(f"ipc://{PORT_ADMIN}")
            if bind_host is not None:
                self._bind_tcp(self.socket_admin, bind_host, 23114)
            self.logger.info(f'Starting Stretch Body Server Admin service on port: {PORT_ADMIN}')

            # Setup command subscribing
            self.socket_cmd = self.context.socket(zmq.SUB)
            self.socket_cmd.setsockopt(zmq.CONFLATE, 1) # Only read latest message
            self.socket_cmd.setsockopt(zmq.SUBSCRIBE, b"") # Subscribe to all topics
            self.socket_cmd.bind(f"ipc://{PORT_COMMAND}")
            if bind_host is not None:
                self._bind_tcp(self.socket_cmd, bind_host, 23115)
            self.logger.info(f'Starting Stretch Body Server Command service on port: {PORT_COMMAND}')

            where = 'on ALL interfaces' if bind_host == '*' else f'on {bind_host}'
            if bind_host is None:
                self.logger.info("Stretch Body Server network access is disabled (local IPC only). Set robot.server.enable_network_access to '*' or an IP address of this machine to allow remote clients.")
            elif use_auth:
                self.logger.info(f'Stretch Body Server network access is ENABLED {where} (TCP ports 23114-23116), with authentication: only authorized clients can connect, and traffic is encrypted.')
            else:
                self.logger.warning(f"""
===============================================

Stretch Body Server network access is ENABLED {where} (TCP ports 23114-23116) WITHOUT AUTHENTICATION.
This is NOT SECURE: the server accepts pickled Python objects, so any host that can reach
{'this machine' if bind_host == '*' else 'that address'} can command the robot and run arbitrary code on it, and traffic is unencrypted.

{server_auth.server_setup_instructions()}

===============================================
""")

            return True
        except server_auth.AuthError as e:
            self._stop_auth()
            self.logger.error(f'Failed to start Stretch Body Server: {e}')
            return False
        except (zmq.ZMQError, RuntimeError) as z:
            self._stop_auth()
            self.logger.error('Failed to start Stretch Body Server. It may already be running.')
            self.logger.error(z)
            return False

    def _stop_auth(self):
        if self.auth is not None:
            self.auth.stop()
            self.auth = None

    def _bind_tcp(self, socket, host, port):
        if self.auth is not None:
            # Set after the IPC bind, so only this TCP endpoint requires CURVE.
            self.auth.secure_socket(socket)
        self._handshake_monitors.append(server_auth.HandshakeMonitor(socket))
        try:
            socket.bind(f"tcp://{host}:{port}")
        except zmq.ZMQError:
            self.logger.error(f"Stretch Body Server could not listen on tcp://{host}:{port} (robot.server.enable_network_access={host!r}). Check that it is '*' or an IP address assigned to this machine, and that the port is free.")
            raise

    def _log_refused_clients(self):
        """Log why remote clients were refused, from the TCP sockets' handshake events."""
        for monitor in self._handshake_monitors:
            for event, value, endpoint in monitor.read():
                if not endpoint.startswith("tcp://"):
                    continue
                reason = server_auth.explain_server_refusal(
                    event, value, self.auth is not None, self.auth.public_key if self.auth is not None else None)
                if reason is None:
                    continue
                generic = event == zmq.EVENT_HANDSHAKE_FAILED_NO_DETAIL
                if generic and time.monotonic() - self._last_specific_refusal < self._refusal_log_throttle.period_s:
                    continue # the precise reason was just logged; a client hanging up after it adds nothing
                if not generic:
                    self._last_specific_refusal = time.monotonic()
                if self._refusal_log_throttle.allow(reason):
                    self.logger.warning(f"{reason} (Repeats are not logged for {self._refusal_log_throttle.period_s:.0f}s.)")

    def stop(self):
        time.sleep(0.1) # Required here for all freewheel, etc. commands to transmit
        for monitor in self._handshake_monitors:
            monitor.close()
        self._handshake_monitors = []
        if self.socket_cmd is not None:
            self.socket_cmd.close(linger=0)
        if self.socket_status is not None:
            self.socket_status.close(linger=0)
        if self.socket_admin is not None:
            self.socket_admin.close(linger=0)
        self._stop_auth() # only after the sockets it secures are closed
        if self.context is not None:
            try:
                self.context.destroy(linger=0)
            except Exception:
                pass

    def dispatch_command_messages(self,cb_dispatch, is_routine_active):
        # Check if messages available
        try:
            message = self.socket_cmd.recv_pyobj(flags=zmq.NOBLOCK)
        except zmq.Again:
            # No new data
            return

        current_time = time.monotonic()

        client_id = message['client_id']
        cmd_priority = message['priority']
        cmd_seq = message.get('seq', None)

        # If a routine is active, extend the lease holder's time
        if is_routine_active:
            self.lease_expiry = current_time + LEASE_TIMEOUT

        # Check if incoming command has a higher priority
        if self.lease_holder_priority is not None and cmd_priority > self.lease_holder_priority:
            # The current lease holder has lower priority, so the new command takes the lease
            self.lease_holder_id = None
            self.lease_holder_priority = None

        # Check if lease has expired
        if self.lease_holder_id is not None and current_time > self.lease_expiry:
            # Client hasn't sent a command in last second, so their lease has expired
            self.lease_holder_id = None
            self.lease_holder_priority = None

        # Check if client is allowed to command
        if self.lease_holder_id is None:
            # New lease
            self.lease_holder_id = client_id
            self.lease_holder_priority = cmd_priority
            self.lease_expiry = current_time + LEASE_TIMEOUT
            self.last_cmd_seq = cmd_seq
        elif client_id == self.lease_holder_id:
            # Renew lease
            if cmd_seq is not None and self.last_cmd_seq is not None:
                if cmd_seq > self.last_cmd_seq + 1:
                    dropped = cmd_seq - self.last_cmd_seq - 1
                    if dropped > 10:
                        self.logger.warning(f"Server fell behind and dropped {dropped} commands from client {client_id} (likely due to ZMQ CONFLATE).")
                    else:
                        self.logger.debug(f"Server conflated {dropped} incoming commands from {client_id}.")
            self.last_cmd_seq = cmd_seq
            self.lease_expiry = current_time + LEASE_TIMEOUT
        else:
            # Reject command. Client doesn't hold the lease.
            return

        # Process command
        cmd_dict = message['cmd_dict']
        result = cb_dispatch(cmd_dict) # result(arr) is the ids of the commands that got dispatched to hardware

    def dispatch_admin_messages(self, cb_dispatch) -> None:
        """
        Handle every pending admin request and send one reply to each.

        A callback that returns bytes answers the request with that payload, which is how
        queries such as firmware_info return data. Any other return value acks the request
        by echoing the message back, so a client can tell an unsupported query (its own
        message comes back) from an answered one.

        Args:
            cb_dispatch: Called with each raw admin message. Returns the reply payload as
                bytes, or None to echo the message.

        Returns:
            None.
        """
        if self.auth is not None:
            self.auth.process_requests() # remote clients can only connect while this is serviced
        self._log_refused_clients()
        while True:
            try:
                message = self.socket_admin.recv(flags=zmq.NOBLOCK)
                reply = cb_dispatch(message)
                self.socket_admin.send(reply if isinstance(reply, bytes) else message)
            except zmq.Again:
                break

    def publish_status(self, s):
        self.socket_status.send_pyobj(s, flags=zmq.NOBLOCK)

    @staticmethod
    def is_server_owned_by_current_user():
        if is_file_owned_by_current_user(PORT_ADMIN):
            return True
        return False
    
    @staticmethod
    def get_server_owning_user():
        return get_file_owner(PORT_ADMIN)


class StretchBodyClient:
    def __init__(self, name=None, ip_address=None, auth_dir=None):
        """
        Parameters
        ----------
        name : str | None, optional
            Client id used for command leases. None generates a unique one.
        ip_address : str | None, optional
            Address of a remote robot to connect to over TCP. None connects to the server on
            this machine over IPC. By default None.
        auth_dir : str | Path | None, optional
            Folder with this machine's client keypair and pinned robot keys, used when connecting
            to a robot that requires authentication. None uses ~/.config/stretch4_body/server_auth.
        """
        self._server_connected=False
        self.admin_poller=None
        self.context=None
        self.socket_cmd=None
        self.socket_admin=None
        self.socket_status=None
        self.client_id= name if name is not None else self.client_id()
        self.ip_address=ip_address
        self.auth_dir = auth_dir
        self._curve_keys = None # (client public, client secret, server public) when the robot's key is pinned
        self._admin_monitor = None
        self._admin_endpoint = None
        self._handshake_events = []
        self.connection_error = None # why the last startup() failed, when it can be told
        self.cmd_seq = 0

        self.logger = logging.getLogger(name='stretch_body_client')

    @property
    def connected(self):
        """Warning: server_connected may become stale; it's not a computed property. Call `check_connection()` to refresh it."""
        return self._server_connected
    
    def check_connection(self):
        """
        Warning: mutation of `self._server_connected` happens here.

        Updates `self._server_connected` with whether the server responds to a ping.
        """
        if self.socket_admin is None:
            self._server_connected = False
            return self._server_connected
        
        ack = self._do_send_recv_admin_str(b"ping")
        self._server_connected = ack is not None

        return self._server_connected

    def free_up_control(self):
        ack = self._do_send_recv_admin_str(b"free_up_control", timeout=3.0)
        self._server_connected = (ack == b"free_up_control")

    @require_connection
    def get_version_info(self, timeout: float = 3.0) -> dict | None:
        """
        Ask the server which stretch4_body it is running.

        This can differ from the installed one, which may have been updated since the
        server started.

        Args:
            timeout: Seconds to wait for the server's reply.

        Returns:
            The server's version_info.get_version_info(), or None if it did not answer or
            predates this query.
        """
        reply = self._do_send_recv_admin_str(ADMIN_VERSION_INFO, timeout=timeout)
        if reply is None:
            # A REQ socket that missed its reply can't send again; reconnect it
            self._connect_admin_socket()
            return None
        if reply == ADMIN_VERSION_INFO:
            return None  # Older server: echoed the unknown request back
        try:
            return json.loads(reply.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self.logger.warning('Server sent an unreadable version_info reply.')
            return None
    
    def trigger_runstop(self, timeout=0.9):
        """Returns True if the server answered within `timeout` seconds that it accepted the run-stop."""
        if self.context is None or self.context.closed:
            return False
        if not self.connected:
            # A failed ping or free_up_control leaves the REQ socket waiting for a reply it will never get
            self._connect_admin_socket()
        ack = self._do_send_recv_admin_str(b"trigger_runstop", timeout=timeout)
        if ack is None:
            # A REQ socket with an unanswered request can't send again, so start fresh for the next request
            self._connect_admin_socket()
        return ack == RUNSTOP_TRIGGERED_ACK

    def client_id(self): 
        pid = os.getpid()
        pname = psutil.Process(pid).name()
        return f"client_{pname}_{pid}_{str(uuid.uuid4())[:8]}"

    def _targets_this_machine(self):
        """True if `self.ip_address` resolves to one of this machine's own addresses."""
        try:
            targets = {info[4][0] for info in socket.getaddrinfo(self.ip_address, None)}
        except (socket.gaierror, UnicodeError):
            return False
        local = {'::1'}
        for if_addrs in psutil.net_if_addrs().values():
            for a in if_addrs:
                local.add(a.address.split('%')[0]) # drop IPv6 zone index, e.g. fe80::1%eth0
        return any(t in local or t.startswith('127.') for t in targets)

    def _remote_user_params_location(self):
        """
        Where the user should set `enable_network_access`, for the connection-failure message.

        If the server being connected to is this machine and its fleet variables are set, give the
        expanded path. Otherwise the server is another robot, whose fleet path and ID this machine
        doesn't know, so leave the variables for the user to fill in on that robot.
        """
        fleet_path = os.environ.get('HELLO_FLEET_PATH')
        fleet_id = os.environ.get('HELLO_FLEET_ID')
        if fleet_path and fleet_id and self._targets_this_machine():
            return f"On this robot, in {os.path.join(fleet_path, fleet_id, 'stretch_user_params.yaml')}"
        return "On the remote robot, in ${HELLO_FLEET_PATH}/${HELLO_FLEET_ID}/stretch_user_params.yaml"

    def _connect_admin_socket(self):
        """
        (Re)create the admin REQ socket and its poller, closing any previous one.

        A REQ socket is stuck once it has sent a request that never got a reply, so a
        failed `check_connection()` leaves it unusable and it has to be replaced.
        """
        self._close_admin_monitor()
        if self.socket_admin is not None:
            if self.admin_poller is not None:
                try:
                    self.admin_poller.unregister(self.socket_admin)
                except Exception:
                    pass
            self.socket_admin.close(linger=0)

        self.socket_admin = self.context.socket(zmq.REQ)
        self.socket_admin.setsockopt(zmq.LINGER, 0) # the purpose of this is to exit without hang when the server socket died, otherwise `socket.close()` waits for all queued commands to go out
        if self.ip_address is not None:
            self._secure(self.socket_admin)
            # Watch the handshake, so a refused connection can be explained instead of looking like a timeout
            self._admin_monitor = server_auth.HandshakeMonitor(self.socket_admin)
            self.socket_admin.connect(f"tcp://{self.ip_address}:23114")
            self._admin_endpoint = self.socket_admin.last_endpoint.decode()
        else:
            self.socket_admin.connect(f"ipc://{PORT_ADMIN}")

        self.admin_poller = zmq.Poller()
        self.admin_poller.register(self.socket_admin, zmq.POLLIN)

    def _secure(self, sock):
        if self._curve_keys is not None:
            server_auth.secure_client_socket(sock, self._curve_keys)

    def _close_admin_monitor(self):
        """Keep the admin socket's handshake events, then stop monitoring it."""
        if self._admin_monitor is not None:
            self._handshake_events += self._admin_monitor.read()
            self._admin_monitor.close()
            self._admin_monitor = None

    def startup(self, *, verbose:bool = True, allow_different_user_connection:bool = False, block_timeout_s:float|None = None):
        """
        Connect this client to the Stretch Body Server.

        Opens the admin (REQ), command (PUB), and status (SUB) sockets, over IPC by
        default or over TCP when this client was constructed with an `ip_address`.

        Parameters
        ----------
        verbose : bool, optional
            If True, log an explanation when the connection cannot be made, by default True.
        allow_different_user_connection : bool, optional
            If True, connect even when the server was started by a different user on this
            machine. If False, the connection is refused in that case, by default False.
        block_timeout_s : float | None, optional
            How long to wait for the server to become available, retrying the connection
            every 100ms. If None, don't wait: try once and return False right away if no
            server responds. If 0, wait forever, so this call never returns if no server
            ever comes up. If greater than 0, wait up to that many seconds before giving
            up and returning False. By default None.

        Returns
        -------
        bool
            True if the client is connected to the server. False if the connection failed,
            in which case the sockets have already been cleaned up with `stop()`.
        """
        if not is_user_in_group('users'):
            if verbose:
                self.logger.error("StretchBodyClient: Cannot connect to the server because the current user is not a member of the 'users' group. The user should be a member of the 'users' group for locks to work properly.")
            return False

        # A robot whose server key is pinned is always reached with CURVE, never downgraded
        self._curve_keys = None
        if self.ip_address is not None:
            try:
                self._curve_keys = server_auth.client_curve_keys(self.ip_address, self.auth_dir)
            except server_auth.AuthError as e:
                self.connection_error = str(e)
                if verbose:
                    self.logger.error(f"StretchBodyClient: Cannot connect to {self.ip_address}: {e}")
                return False

        # Start admin REQ-REP connection
        self.connection_error = None
        self._handshake_events = []
        self.context = zmq.Context()
        self._connect_admin_socket()

        self.check_connection()

        if not self.connected and block_timeout_s is not None:
            if verbose:
                self.logger.info("StretchBodyClient: Waiting for the Stretch Body Server to become available...")
            deadline = None if block_timeout_s == 0 else time.time() + block_timeout_s
            while not self.connected and (deadline is None or time.time() < deadline):
                time.sleep(0.1)
                # A REQ socket with an unanswered request can't send again, so start fresh each retry
                self._connect_admin_socket()
                self.check_connection()

        self._close_admin_monitor()
        if not self.connected and self.ip_address is not None:
            # If the server answered at all, ask it which mechanism it requires, so the reason doesn't
            # depend on which side noticed a mismatch first.
            refused_key = any(e == zmq.EVENT_HANDSHAKE_FAILED_AUTH for e, _, _ in self._handshake_events)
            mechanism = (server_auth.probe_server_mechanism(self._admin_endpoint)
                         if self._handshake_events and self._admin_endpoint and not refused_key else None)
            self.connection_error = server_auth.explain_client_refusal(
                self._handshake_events, self.ip_address, self._curve_keys is not None,
                self._curve_keys[0] if self._curve_keys is not None else None, mechanism)

        if not self.connected:
            if verbose and self.connection_error is not None:
                reason = "\n".join(f"StretchBodyClient: {line}" for line in self.connection_error.splitlines())
                self.logger.error(f"""
===============================================

StretchBodyClient: Not able to connect to the Stretch Body Server at {self.ip_address}.
{reason}

===============================================

""")
            elif verbose and self.ip_address is not None:
                self.logger.error(f"""
===============================================

StretchBodyClient: Not able to connect to the Stretch Body Server at {self.ip_address} (TCP ports 23114-23116).
StretchBodyClient: Check that the server is running on that robot (stretch_body_server --launch).
StretchBodyClient: Network access is disabled on the server by default.
StretchBodyClient: {self._remote_user_params_location()}, set:

robot:
  server:
    enable_network_access: '*' # or ip address of the remote machine

StretchBodyClient: then restart its server.

===============================================

""")
            elif verbose:
                self.logger.error("""
===============================================
                  
StretchBodyClient: Not able to connect to Stretch Body Server. Check that server is running
StretchBodyClient: Try running the server with stretch_body_server --launch
                  
===============================================
                  
""")
            self.stop()
            return False
        
        # The ownership check reads the local IPC socket file, so it only applies to a local server.
        # For a remote server (ip_address set) that file belongs to this machine, not the robot, and may not exist.
        if self.ip_address is None and not allow_different_user_connection and not StretchBodyServer.is_server_owned_by_current_user():
            if verbose:
                self.logger.error(f"""
===============================================
                
StretchBodyClient: A server is already running, but it was started by a different user ({StretchBodyServer.get_server_owning_user()}).
StretchBodyClient: You can run `stretch_body_server --kill` to forcefully end the other user's session.
                
===============================================
                
""")
            self.stop()
            return False

        # Start command PUB connection
        self.socket_cmd = self.context.socket(zmq.PUB)
        self.socket_cmd.setsockopt(zmq.SNDHWM, 1)
        self.socket_cmd.setsockopt(zmq.CONFLATE, 1)
        self.socket_cmd.setsockopt(zmq.LINGER, 0) # the purpose of this is to exit without hang when the server socket died, otherwise `socket.close()` waits for all queued commands to go out
        if self.ip_address is not None:
            self._secure(self.socket_cmd)
            self.socket_cmd.connect(f"tcp://{self.ip_address}:23115")
        else:
            self.socket_cmd.connect(f"ipc://{PORT_COMMAND}")

        # Start status SUB connection
        self.socket_status = self.context.socket(zmq.SUB)
        self.socket_status.setsockopt(zmq.CONFLATE, 1) # Only read latest message
        self.socket_status.setsockopt(zmq.SUBSCRIBE, b"") # Subscribe to all topics
        self.socket_status.setsockopt(zmq.LINGER, 0) # the purpose of this is to exit without hang when the server socket died, otherwise `socket.close()` waits for all queued commands to go out
        if self.ip_address is not None:
            self._secure(self.socket_status)
            self.socket_status.connect(f"tcp://{self.ip_address}:23116")
        else:
            self.socket_status.connect(f"ipc://{PORT_STATUS}")

        return True

    def stop(self):
        time.sleep(0.1) # Required here for all freewheel, etc. commands to transmit
        self._close_admin_monitor()
        if self.socket_cmd is not None:
            self.socket_cmd.close(linger=0)
        if self.socket_status is not None:
            self.socket_status.close(linger=0)
        if self.socket_admin is not None:
            if self.admin_poller is not None:
                try:
                    self.admin_poller.unregister(self.socket_admin)
                except Exception:
                    pass
            self.socket_admin.close(linger=0)
        if self.context is not None:
            try:
                self.context.destroy(linger=0)
            except Exception:
                pass
        self._server_connected = False

    def __del__(self):
        try:
            self.stop()
        except Exception:
            pass

    @require_connection
    def _do_recv_status(self):        
        try:
            message = self.socket_status.recv_pyobj(flags=zmq.NOBLOCK)
            return message
        except zmq.Again:
            # No new data
            return None

    @require_connection
    def _do_send_cmd(self, cmd_dict, priority=0):
        self.cmd_seq += 1
        # Attach client_id
        message = {'client_id': self.client_id, 'cmd_dict': cmd_dict, 'priority': priority, 'seq': self.cmd_seq}

        # Send the message
        self.socket_cmd.send_pyobj(message)

    @require_connection
    def do_send_recv_admin_str(self, send, timeout=1.0):
        return self._do_send_recv_admin_str(send, timeout)
        
    def _do_send_recv_admin_str(self, send, timeout=1.0):
        try:
            self.socket_admin.send(send)

            # Poll to check if a status message is available within the timeout period
            if self.admin_poller.poll(int(timeout * 1000)):
                message = self.socket_admin.recv(flags=zmq.NOBLOCK)
                return message
        except zmq.ZMQError as e:
            return None