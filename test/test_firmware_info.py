"""Tests for reading board firmware through the stretch_body_server (the firmware_info admin query)."""

import json
import unittest
from types import SimpleNamespace
from unittest import mock

import zmq

from stretch4_body.core.client_server import ADMIN_FIRMWARE_INFO, StretchBodyServer
from stretch4_body.core.factory.firmware_installed import FirmwareInstalled, device_names
from stretch4_body.robot.robot_client import RobotClient
from stretch4_body.robot.robot_server import RobotServer

SERVER_INFO = {
    'hello-power-periph': {
        'board_info': {'board_variant': 'PowerPeriph.3', 'firmware_version': 'hello-pimu2.v0.1.38p13',
                       'protocol_version': 'p13', 'hardware_id': 3},
        'supported_protocols': ['p12', 'p13']},
    'hello-motor-lift': {
        'board_info': {'board_variant': 'Stepper.6', 'firmware_version': 'hello-stepper2.v0.9.0p9',
                       'protocol_version': 'p9', 'hardware_id': 6},
        'supported_protocols': ['p10']},
}


def _board(name: str, firmware: str | None, hw_valid: bool = True) -> SimpleNamespace:
    """
    Build a stand-in for a Stepper or PowerPeriph that has started up.

    Args:
        name: The device name.
        firmware: The firmware version it reported, or None if it never reported one.
        hw_valid: Whether its transport started.

    Returns:
        An object with the attributes RobotServer.get_firmware_info reads.
    """
    return SimpleNamespace(name=name, hw_valid=hw_valid, _supported_protocols={'p13': None},
                           board_info={'firmware_version': firmware, 'protocol_version': 'p13', 'hardware_id': 1})


class TestAdminReplies(unittest.TestCase):
    """StretchBodyServer.dispatch_admin_messages."""

    def test_reply_or_echo(self) -> None:
        """
        A callback's bytes are sent as the reply; anything else echoes the request.

        Returns:
            None.
        """
        server = StretchBodyServer.__new__(StretchBodyServer)
        pending = [b'firmware_info', b'ping', b'unknown']
        sent = []
        server.socket_admin = mock.Mock()
        server.socket_admin.recv.side_effect = lambda flags: pending.pop(0) if pending else (_ for _ in ()).throw(
            zmq.Again())
        server.socket_admin.send.side_effect = sent.append

        def dispatch(message: bytes) -> bytes | None:
            if message == b'firmware_info':
                return b'{"x": 1}'
            return message if message == b'ping' else None

        server.dispatch_admin_messages(dispatch)
        self.assertEqual(sent, [b'{"x": 1}', b'ping', b'unknown'])


class TestServerFirmwareInfo(unittest.TestCase):
    """RobotServer.get_firmware_info and its admin query."""

    def test_reports_started_boards(self) -> None:
        """
        Boards that started and reported a version are included; the rest are left out.

        Returns:
            None.
        """
        subsystems = {
            'lift': SimpleNamespace(motor=_board('hello-motor-lift', 'hello-stepper2.v0.9.1p13')),
            'arm': SimpleNamespace(motor=_board('hello-motor-arm', None)),
            'omnibase': SimpleNamespace(wheels=[_board(f'hello-motor-omni-{i}', 'hello-stepper2.v0.9.1p13',
                                                       hw_valid=i != 2) for i in range(3)]),
            'power_periph': _board('power_periph', 'hello-pimu2.v0.1.38p13'),
        }
        server = RobotServer.__new__(RobotServer)
        server.get_subsystem = subsystems.get

        info = server.get_firmware_info()
        self.assertEqual(sorted(info), ['hello-motor-lift', 'hello-motor-omni-0', 'hello-motor-omni-1',
                                        'hello-power-periph'])
        self.assertEqual(info['hello-power-periph']['supported_protocols'], ['p13'])
        self.assertEqual(json.loads(server._cb_admin_dispatch(ADMIN_FIRMWARE_INFO)), info)


class TestClientFirmwareInfo(unittest.TestCase):
    """RobotClient.get_firmware_info."""

    def setUp(self) -> None:
        """
        Build a RobotClient with a mocked connection.

        Returns:
            None.
        """
        self.client = RobotClient.__new__(RobotClient)
        self.client.client = mock.Mock()
        self.client.logger = mock.Mock()
        patcher = mock.patch.object(RobotClient, 'connected', new_callable=mock.PropertyMock, return_value=True)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_decodes_reply(self) -> None:
        """
        The server's JSON reply is returned as a dict.

        Returns:
            None.
        """
        self.client.client.do_send_recv_admin_str.return_value = json.dumps(SERVER_INFO).encode()
        self.assertEqual(self.client.get_firmware_info(), SERVER_INFO)

    def test_old_server_echo(self) -> None:
        """
        A server that predates the query echoes it back, which reads as None.

        Returns:
            None.
        """
        self.client.client.do_send_recv_admin_str.return_value = ADMIN_FIRMWARE_INFO
        self.assertIsNone(self.client.get_firmware_info())

    def test_no_reply_reconnects(self) -> None:
        """
        No reply returns None and replaces the stuck REQ socket.

        Returns:
            None.
        """
        self.client.client.do_send_recv_admin_str.return_value = None
        self.assertIsNone(self.client.get_firmware_info())
        self.client.client._connect_admin_socket.assert_called_once()


class TestDeviceNames(unittest.TestCase):
    """device_names."""

    def test_read_from_robot_params(self) -> None:
        """
        Steppers come from their params sections, other boards from their usb_name.

        Returns:
            None.
        """
        robot_params = {
            'hello-motor-lift': {'gains': {}},
            'hello-motor-arm': {'gains': {}},
            'hello-motor-omni-9': {'serial_no': 'NA'},     # No stepper gains: not a stepper section
            'power_periph': {'usb_name': '/dev/hello-power-periph'},
            'esp32': {'usb_name': '/dev/hello-esp32'},
            'lift': {'usb_name': '/dev/hello-motor-lift'},
        }
        with mock.patch('stretch4_body.core.factory.firmware_installed.RobotParams.get_params',
                        return_value=({}, robot_params)):
            self.assertEqual(device_names(), ('hello-motor-arm', 'hello-motor-lift', 'hello-power-periph',
                                              'hello-esp32', 'hello-pixart-j3'))

    def test_se4_params(self) -> None:
        """
        The SE4 params name every board the firmware tools expect.

        Returns:
            None.
        """
        self.assertEqual(set(device_names()), {
            'hello-motor-lift', 'hello-motor-arm', 'hello-motor-omni-0', 'hello-motor-omni-1',
            'hello-motor-omni-2', 'hello-power-periph', 'hello-pixart-j3', 'hello-esp32'})


class TestFirmwareInstalledFromServer(unittest.TestCase):
    """FirmwareInstalled.from_server."""

    def test_table_matches_direct_query_form(self) -> None:
        """
        The table built from the server's reply has the form a direct query produces.

        Returns:
            None.
        """
        use = {d: d in ('hello-power-periph', 'hello-motor-lift', 'hello-motor-arm') for d in device_names()}
        installed = FirmwareInstalled.from_server(use, SERVER_INFO)

        self.assertTrue(installed.is_version_known('hello-power-periph'))
        self.assertEqual(str(installed.get_version('hello-power-periph')), 'hello-pimu2.v0.1.38p13')
        self.assertTrue(installed.config_info['hello-power-periph']['installed_protocol_valid'])
        self.assertFalse(installed.config_info['hello-motor-lift']['installed_protocol_valid'])
        self.assertFalse(installed.is_device_valid('hello-motor-arm'))   # Requested, not reported by the server
        self.assertIsNone(installed.config_info['hello-motor-omni-0'])   # Not requested


if __name__ == '__main__':
    unittest.main()
