"""Tests for the nominal fleet directory stand-in and adopting a robot's parameters over the robot_params admin query."""

import copy
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import stretch4_body.utils.fleet_directory as fleet_directory
from stretch4_body.core.client_server import ADMIN_ROBOT_PARAMS
from stretch4_body.core.robot_params import RobotParams
from stretch4_body.robot.robot_client import RobotClient
from stretch4_body.robot.robot_server import RobotServer


class TestEnsureFleetDirectory(unittest.TestCase):
    """ensure_fleet_directory and is_nominal_fleet_directory."""

    def setUp(self) -> None:
        """
        Point the stand-in at a temporary directory and isolate the fleet variables.

        Returns:
            None.
        """
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        for patcher in (mock.patch.object(fleet_directory, 'NOMINAL_FLEET_PATH', Path(self.tmp.name) / 'fleet'),
                        mock.patch.dict(os.environ)):
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_existing_environment_is_kept(self) -> None:
        """
        A fleet directory that is already set is returned as-is and nothing is written.

        Returns:
            None.
        """
        os.environ['HELLO_FLEET_PATH'], os.environ['HELLO_FLEET_ID'] = '/robot/fleet', 'stretch-se4-1234'
        self.assertEqual(fleet_directory.ensure_fleet_directory(), Path('/robot/fleet/stretch-se4-1234'))
        self.assertFalse(fleet_directory.NOMINAL_FLEET_PATH.exists())
        self.assertFalse(fleet_directory.is_nominal_fleet_directory())

    def test_stand_in_written_when_unset(self) -> None:
        """
        Without fleet variables a stand-in naming the model (and the tool, if given) is written and exported.

        Returns:
            None.
        """
        os.environ.pop('HELLO_FLEET_PATH', None)
        os.environ.pop('HELLO_FLEET_ID', None)
        directory = fleet_directory.ensure_fleet_directory(tool_name='eoa_wrist_dw4_tool_pg4')

        self.assertEqual(directory, fleet_directory.NOMINAL_FLEET_PATH / fleet_directory.NOMINAL_FLEET_ID)
        config = (directory / 'stretch_configuration_params.yaml').read_text()
        self.assertIn('model_name: SE4', config)
        self.assertIn('tool: eoa_wrist_dw4_tool_pg4', config)
        self.assertTrue((directory / 'stretch_user_params.yaml').exists())
        self.assertTrue((fleet_directory.NOMINAL_FLEET_PATH / 'log' / 'stretch_body_logger').is_dir())
        self.assertTrue(fleet_directory.is_nominal_fleet_directory())


class TestServerRobotParams(unittest.TestCase):
    """RobotServer's robot_params admin query and its refusal to run on the stand-in."""

    def test_admin_reply(self) -> None:
        """
        The reply carries the server's fleet id and both parameter dicts as JSON.

        Returns:
            None.
        """
        server = RobotServer.__new__(RobotServer)
        server.user_params = {'robot': {'tool': 'eoa_wrist_dw4_tool_pg4'}}
        server.robot_params = {'robot': {'tool': 'eoa_wrist_dw4_tool_pg4', 'limits': (0.0, 1.0)}}
        with mock.patch.dict(os.environ, {'HELLO_FLEET_ID': 'stretch-se4-1234'}):
            reply = json.loads(server._cb_admin_dispatch(ADMIN_ROBOT_PARAMS))
        self.assertEqual(reply, {'fleet_id': 'stretch-se4-1234', 'user_params': server.user_params,
                                 'robot_params': {'robot': {'tool': 'eoa_wrist_dw4_tool_pg4', 'limits': [0.0, 1.0]}}})

    def test_refuses_nominal_stand_in(self) -> None:
        """
        startup() returns False on the stand-in before touching any hardware.

        Returns:
            None.
        """
        server = SimpleNamespace(logger=mock.Mock())
        with mock.patch('stretch4_body.robot.robot_server.is_nominal_fleet_directory', return_value=True), \
                mock.patch('stretch4_body.robot.robot_server.RobotCore.startup') as core_startup:
            self.assertFalse(RobotServer.startup(server))
        core_startup.assert_not_called()
        server.logger.error.assert_called_once()


class TestClientRobotParams(unittest.TestCase):
    """RobotClient.get_robot_params and adopting the reply on connection."""

    def setUp(self) -> None:
        """
        Snapshot the shared parameters, so tests that replace them can restore them.

        Returns:
            None.
        """
        user, robot = RobotParams.get_params()
        saved = (copy.deepcopy(user), copy.deepcopy(robot))
        self.addCleanup(lambda: RobotParams.replace_params(*saved))

    def _client(self, ip_address: str | None) -> RobotClient:
        """
        Build a RobotClient whose connection is mocked.

        Args:
            ip_address: The address the client was constructed with.

        Returns:
            The client, with its subsystems built from the currently loaded parameters.
        """
        client = RobotClient(ip_address=ip_address)
        client.client = mock.Mock(ip_address=ip_address)
        client.logger = mock.Mock()
        return client

    def _robot_reply(self, tool: str) -> dict:
        """
        Build the reply a robot running with tool would send, from RobotParams in a subprocess.

        Args:
            tool: The end of arm the robot reports.

        Returns:
            The decoded robot_params reply.
        """
        with tempfile.TemporaryDirectory() as tmp:
            fleet_path = Path(tmp) / 'fleet'
            env = {k: v for k, v in os.environ.items() if k not in ('HELLO_FLEET_PATH', 'HELLO_FLEET_ID')}
            with mock.patch.object(fleet_directory, 'NOMINAL_FLEET_PATH', fleet_path), \
                    mock.patch.dict(os.environ, env, clear=True):
                fleet_directory.ensure_fleet_directory(tool_name=tool)
                env = dict(os.environ)
            out = subprocess.run(
                [sys.executable, '-c', 'import json; from stretch4_body.core.robot_params import RobotParams; '
                                       'print(json.dumps(RobotParams.get_params()))'],
                env=env, capture_output=True, text=True, check=True).stdout
        user, robot = json.loads(out.strip().splitlines()[-1])
        robot['robot']['serial_no'] = 'stretch-se4-1234'
        return {'fleet_id': 'stretch-se4-1234', 'user_params': user, 'robot_params': robot}

    def test_ip_connection_adopts_robot_params(self) -> None:
        """
        Over the network the robot's parameters replace the local ones and the end of arm is rebuilt for its tool.

        Returns:
            None.
        """
        client = self._client('10.0.0.2')
        local_logging = client.robot_params['logging']
        old_end_of_arm = client.end_of_arm
        reply = self._robot_reply('eoa_wrist_dw4_tool_pg4')
        client.client.do_send_recv_admin_str.return_value = json.dumps(reply).encode()

        self.assertTrue(client._on_client_connected())
        self.assertEqual(client.params['tool'], 'eoa_wrist_dw4_tool_pg4')
        self.assertEqual(client.robot_params['robot']['serial_no'], 'stretch-se4-1234')
        self.assertIs(client.robot_params['logging'], local_logging)
        self.assertIsNot(client.end_of_arm, old_end_of_arm)
        self.assertEqual(client.end_of_arm.name, 'eoa_wrist_dw4_tool_pg4')
        self.assertIs(client.status['end_of_arm'], client.end_of_arm.status)

    def test_local_connection_is_left_alone(self) -> None:
        """
        A local connection on a real fleet directory does not ask the server for parameters.

        Returns:
            None.
        """
        client = self._client(None)
        with mock.patch('stretch4_body.robot.robot_client.is_nominal_fleet_directory', return_value=False):
            self.assertTrue(client._on_client_connected())
        client.client.do_send_recv_admin_str.assert_not_called()

    def test_old_server_keeps_local_params(self) -> None:
        """
        A server that echoes the query back leaves the parameters and subsystems as they were.

        Returns:
            None.
        """
        client = self._client('10.0.0.2')
        tool, end_of_arm = client.params['tool'], client.end_of_arm
        client.client.do_send_recv_admin_str.return_value = ADMIN_ROBOT_PARAMS

        self.assertTrue(client._on_client_connected())
        self.assertEqual(client.params['tool'], tool)
        self.assertIs(client.end_of_arm, end_of_arm)
        client.logger.warning.assert_called_once()

    def test_no_reply_reconnects(self) -> None:
        """
        No reply returns None and replaces the stuck REQ socket.

        Returns:
            None.
        """
        client = self._client('10.0.0.2')
        client.client.do_send_recv_admin_str.return_value = None
        self.assertIsNone(client.get_robot_params())
        client.client._connect_admin_socket.assert_called_once()


if __name__ == '__main__':
    unittest.main()
