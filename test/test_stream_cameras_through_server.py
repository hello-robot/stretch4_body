"""The stream_*() camera functions getting their frames from the Stretch Body Server, with fake devices."""
import itertools
import json
import threading
import time

import numpy as np
import pytest

from stretch4_body.subsystem.cameras import (
    stream_gripper_camera,
    stream_left_camera,
    stream_left_camera_compressed,
    stream_left_right_center_camera,
)
from stretch4_body.subsystem.cameras import stream_cameras
from stretch4_body.subsystem.cameras.adapters.sensor_client_camera_adapter import is_sensor_server_running
from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
from test_sensors import client, sources, start_server, status_publisher  # noqa: F401 (fixtures)


class OpenedDirectly(Exception):
    pass


@pytest.fixture(autouse=True)
def no_real_cameras(monkeypatch):
    def refuse(*args, **kwargs):
        raise OpenedDirectly

    monkeypatch.setattr(RGBCameras, "start", refuse)
    monkeypatch.setattr(RGBCameras, "start_synced", refuse)


def test_detects_the_server(start_server, tmp_path):
    assert not is_sensor_server_running()
    start_server()
    assert is_sensor_server_running()
    (tmp_path / "sensors").unlink()
    (tmp_path / "sensors").touch()  # What a server that crashed can leave behind.
    assert not is_sensor_server_running()


def test_opens_the_camera_without_a_server(start_server):
    with pytest.raises(OpenedDirectly):
        stream_left_camera()


def test_one_camera(client, sources):
    now = time.monotonic()
    frames = list(itertools.islice(stream_left_camera(), 5))
    assert [frame.image.shape for frame in frames] == [(6, 4, 3)] * 5  # Rotated by the usual pipeline.
    assert frames[0].image_raw.shape == (4, 6, 3)
    assert all(a.timestamp < b.timestamp for a, b in itertools.pairwise(frames))
    assert 0 <= frames[0].timestamp - now < 5  # The monotonic clock, as when the camera is opened directly.
    assert next(stream_left_camera(is_rotate=False)).image.shape == (4, 6, 3)


def test_center_does_not_slow_down_left_and_right(client, sources):
    stream = stream_left_right_center_camera()
    next(frame for frame in stream if frame.center is not None)
    started = time.monotonic()
    frames = list(itertools.islice(stream, 30))
    assert time.monotonic() - started < 1.0
    assert all(frame.left is not None and frame.right is not None for frame in frames)
    assert sources["head"].opened_with == [{"head_left", "head_right", "head_center"}]


def test_gripper_with_imu(client):
    readings = []
    stream = stream_gripper_camera(on_imu=readings.append)
    for frame in itertools.islice(stream, 20):
        assert frame.left is not None and frame.depth is not None
        assert abs(frame.timestamp - frame.right.timestamp) < 1e-6
    numbers = [reading.angular_velocity[2] for reading in readings]
    assert len(numbers) > 5 and np.all(np.diff(numbers) == 1)
    threads = [thread for thread in threading.enumerate() if thread.name == "SensorClientImu"]
    stream.close()
    del stream
    for thread in threads:
        thread.join(timeout=3.0)
        assert not thread.is_alive()


def test_direct_and_unsupported_requests_open_the_camera(client, monkeypatch):
    with pytest.raises(OpenedDirectly):
        stream_left_camera(is_direct=True)
    warnings = []
    monkeypatch.setattr(stream_cameras.logger, "warning", warnings.append)
    with pytest.raises(OpenedDirectly):
        stream_gripper_camera(enable_pointcloud=True)
    assert "enable_pointcloud" in warnings[0]


def test_custom_configuration_goes_through_the_server(client, sources):
    next(stream_left_camera(config=RGBCameras.head_left.config_with(fps=10)))
    assert json.loads(sources["head"].configs_opened_with[-1]["head_left"])["fps"] == 10
    next(stream_left_right_center_camera(configs={RGBCameras.head_center: RGBCameras.head_center.config_with(fps=5)}))
    assert json.loads(sources["head"].configs_opened_with[-1]["head_center"])["fps"] == 5


def test_only_compressed_functions_ask_for_jpeg(client, sources):
    raw = stream_left_camera(is_run_pipeline=False)
    assert next(raw).image.shape == (4, 6, 3)
    assert sources["head"].jpeg_opened_with == [{}]
    compressed = stream_left_camera_compressed(is_run_pipeline=False)
    assert next(compressed).is_compressed()
    assert set(sources["head"].jpeg_opened_with[-1]) == {"head_left"}
    frame = next(raw)  # Still raw, as when the camera is opened directly.
    assert not frame.is_compressed() and frame.image.shape == (4, 6, 3)
