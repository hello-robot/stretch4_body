import datetime
import json
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from stretch4_body.robot import robot_server
from stretch4_body.subsystem.cameras.adapters import luxonis_camera_adapter as luxonis
from stretch4_body.subsystem.cameras.adapters.luxonis_gripper_camera_adapter import GripperCameraLuxonis
from stretch4_body.subsystem.cameras.adapters.luxonis_synced_camera_adapter import SyncedCameraLuxonis
from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras


class TestCameraHealth(unittest.TestCase):
    def test_adapter_frames_and_health(self):
        for adapter_type, synced in (
            (luxonis.LuxonisCameraAdapter, False),
            (GripperCameraLuxonis, True),
            (SyncedCameraLuxonis, True),
            (SyncedCameraLuxonis, False),
        ):
            with self.subTest(adapter=adapter_type.__name__, synced=synced), \
                 tempfile.TemporaryDirectory() as directory, \
                 patch.object(luxonis, 'CAMERA_HEALTH_DIR', directory), \
                 patch.object(luxonis.time, 'monotonic') as clock:
                adapter = adapter_type.__new__(adapter_type)
                adapter._camera_health = {}
                adapter.is_open = lambda: True
                adapter.stop_event = None
                adapter.do_sync_frames = synced
                adapter.enable_pointcloud = False
                gripper = adapter_type is GripperCameraLuxonis
                adapter.left = (RGBCameras.gripper_left if gripper else RGBCameras.head_left).config_with(fps=4)
                adapter.right = (RGBCameras.gripper_right if gripper else RGBCameras.head_right).config_with(fps=4)
                adapter.center = RGBCameras.head_center.config_with(fps=2)
                adapter.camera_config = adapter.left
                adapter.device = SimpleNamespace(
                    getChipTemperature=Mock(return_value=SimpleNamespace(average=42.0)),
                    getLeonCssCpuUsage=Mock(return_value=SimpleNamespace(average=0.2)),
                )
                image = np.zeros((2, 3, 3), dtype=np.uint8)
                message = Mock()
                message.getType.return_value = luxonis.dai.ImgFrame.Type.BITSTREAM
                message.getData.return_value = image
                message.getFrame.return_value = image
                adapter.output_queue = Mock()
                adapter.output_queue.get.return_value = message
                adapter.left_output = adapter.right_output = adapter.output_queue
                adapter.center_output = Mock()
                adapter.center_output.tryGet.return_value = message
                group = {'left': message, 'right': message, 'depth': message}
                if gripper:
                    group = Mock()
                    group.getMessageNames.return_value = ['left', 'right', 'depth']
                    group.__getitem__ = Mock(return_value=message)
                adapter.q_sync = Mock()
                adapter.q_sync.get.return_value = group
                frames = adapter.get_frames()
                role = 'gripper' if gripper else 'head'
                path = os.path.join(directory, f'camera_{role}.json')

                for now, sequence in ((100.0, 10), (100.25, 11), (100.75, 13), (101.0, 14)):
                    clock.return_value = now
                    message.getTimestamp.return_value = datetime.timedelta(seconds=now)
                    message.getSequenceNum.return_value = sequence
                    delivered = next(frames)
                    delivered = delivered if adapter_type is luxonis.LuxonisCameraAdapter else delivered.left
                    self.assertIs(delivered.image, image)
                    self.assertEqual(delivered.frame_number, sequence)
                    self.assertEqual(delivered.timestamp, now)
                    if now < 101.0:
                        self.assertFalse(os.path.exists(path))

                with open(path) as f:
                    health = json.load(f)
                self.assertEqual(health['role'], role)
                self.assertTrue(health['process_name'])
                self.assertGreater(health['process_start_time'], 0)
                self.assertEqual(health['chip_temperature_c'], 42.0)
                self.assertEqual(health['leon_css_cpu_usage'], 0.2)
                self.assertNotIn('leon_mss_cpu_usage', health)
                self.assertEqual(health['streams'][adapter.left.camera_type.name], {
                    'frames': 4, 'dropped_frames': 1, 'late_frames': 1,
                    'max_gap_s': 0.5, 'fps': 3, 'configured_fps': 4,
                    'resolution': list(adapter.left.image_size[::-1]),
                })
                self.assertEqual(os.listdir(directory), [f'camera_{role}.json'])
                if adapter_type is not luxonis.LuxonisCameraAdapter:
                    self.assertEqual(adapter.camera_health['streams'][adapter.right.camera_type.name]['frames'], 4)
                if adapter_type is SyncedCameraLuxonis:
                    self.assertEqual(adapter.camera_health['streams']['head_center']['frames'], 4)
                    self.assertEqual(adapter.camera_health['streams']['head_center']['configured_fps'], 2)

                for now in (102.0, 110.9, 111.0):
                    clock.return_value = now
                    next(frames)
                adapter.device.getChipTemperature.assert_called_once()
                clock.return_value = 112.0
                adapter.device.getChipTemperature.side_effect = RuntimeError('disconnected')
                next(frames)
                self.assertEqual(adapter.device.getChipTemperature.call_count, 2)
                with open(path) as f:
                    self.assertNotIn('chip_temperature_c', json.load(f))
                clock.return_value = 113.0
                with patch.object(luxonis.os, 'replace', side_effect=OSError('read only')):
                    next(frames)
                self.assertEqual(os.listdir(directory), [f'camera_{role}.json'])

    def test_server_health_cache_and_expiry(self):
        server = robot_server.RobotServer.__new__(robot_server.RobotServer)
        server._sensor_health = {}
        server.last_sensor_health_update = -float('inf')
        server.status = {'server': {'status_id': 0}, 'sensors': {}}
        server.state = 'RUNNING'
        server.update_cpu_status = Mock()
        server.server = Mock(lease_holder_id=None, lease_holder_priority=None, lease_expiry=0.0)

        with tempfile.TemporaryDirectory() as directory, \
             patch.object(robot_server, 'SERVER_ZMQ_SOCKET_DIR', directory), \
             patch.object(robot_server.time, 'monotonic') as clock, \
             patch.object(robot_server.time, 'time') as wall_clock:
            clock.return_value = 100.0
            wall_clock.return_value = 1000.0
            server.publish_status_msg()
            self.assertEqual(server.status['sensors'], {})
            health_dir = os.path.join(directory, 'health')
            os.mkdir(health_dir)
            for name, mtime, contents in (
                ('camera_head.json', 1000.0, '{"frames": 30}'),
                ('camera_gripper.json', 990.0, '{"frames": 20}'),
                ('camera_wrist.json', 940.0, '{}'),
                ('broken.json', 1000.0, '{'),
                ('list.json', 1000.0, '[]'),
                ('camera_head.json.1.tmp', 1000.0, '{}'),
            ):
                path = os.path.join(health_dir, name)
                with open(path, 'w') as f:
                    f.write(contents)
                os.utime(path, (mtime, mtime))

            clock.return_value = 100.5
            with patch.object(robot_server.os, 'scandir') as scan:
                server.publish_status_msg()
                scan.assert_not_called()
            clock.return_value = 101.0
            wall_clock.return_value = 1001.0
            server.publish_status_msg()
            self.assertEqual(server.status['sensors'], {
                'camera_head': {'frames': 30, 'age_s': 1.0, 'stale': False},
                'camera_gripper': {'frames': 20, 'age_s': 11.0, 'stale': True},
            })
            os.remove(os.path.join(health_dir, 'camera_head.json'))
            clock.return_value = 105.0
            wall_clock.return_value = 1005.0
            server.publish_status_msg()
            self.assertTrue(server.status['sensors']['camera_head']['stale'])
            clock.return_value = 160.0
            wall_clock.return_value = 1060.0
            server.publish_status_msg()
            self.assertEqual(server.status['sensors'], {})
            clock.return_value = 161.0
            with patch.object(robot_server.os, 'scandir', side_effect=PermissionError):
                server.publish_status_msg()
            self.assertEqual(server.status['sensors'], {})
            self.assertEqual(server.server.publish_status.call_count, 6)
