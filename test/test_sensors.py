"""SensorClient and the sensor server, with fake devices: no robot or ROS needed."""
import itertools
import json
import os
import socket
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import zmq

from stretch4_body.robot.robot_client import RobotClient
from stretch4_body.subsystem.sensors import (
    SensorClient,
    SensorConnectionError,
    SensorError,
    SensorTimeoutError,
)
from stretch4_body.subsystem.sensors import hub as hub_module
from stretch4_body.subsystem.sensors import payloads
from stretch4_body.subsystem.sensors import sensor_server as sensor_server_module
from stretch4_body.subsystem.sensors import server_connection
from stretch4_body.subsystem.cameras.detectors.detector_ai_models import AIModelWrapper
from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
from stretch4_body.subsystem.cameras.models.imu_sample import ImuSample
from stretch4_body.subsystem.sensors.hub import SensorHub
from stretch4_body.subsystem.sensors.joint_states import extract_joint_states
from stretch4_body.subsystem.sensors.frames import SyncedImageFrame
from stretch4_body.subsystem.sensors.payloads import ImageDecoder, ImageOptions
from stretch4_body.subsystem.sensors.sensor_server import SensorServer, SensorServerProcess
from stretch4_body.subsystem.sensors.sources import Jpeg, LidarPoints, SensorSource
from stretch4_body.subsystem.sensors.streams import SensorStreams, StreamSpec
from stretch4_body.subsystem.sensors.sync import LidarClock, Sample, select_synced, system_clock_offset, to_monotonic
from stretch4_body.subsystem.sensors.wire import pack, unpack


LEVEL_OPTICAL_ORIENTATION = np.array([-np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)])
"""Turns the optical frame's "up", which is -y, into the world's, which is +z."""


class FakeSource(SensorSource):
    """Delivers a frame on each open channel at `rate_hz`. `optional` channels are only opened when wanted."""

    def __init__(self, name, always, optional=(), rate_hz=100.0):
        super().__init__()
        self.description = name
        self.always, self.optional, self.rate_hz = frozenset(always), frozenset(optional), rate_hz
        self.opened_with = []
        self.configs_opened_with = []
        self.jpeg_opened_with = []
        self.fail_with = None
        self.frozen = False

    def _open_device(self, channels, configs, jpeg):
        self.opened_with.append(self.always | (channels & self.optional))
        self.configs_opened_with.append(configs)
        self.jpeg_opened_with.append({channel: settings for channel, settings in jpeg.items() if channel in self.opened_with[-1]})
        return self.opened_with[-1]

    def _read(self):
        for number in itertools.count():
            time.sleep(1.0 / self.rate_hz)
            if self.fail_with is not None:
                raise self.fail_with
            now = time.monotonic()
            yield None if self.frozen else [(channel, now, self._frame(channel, number)) for channel in self.channels]

    def _frame(self, channel, number):
        if channel.startswith("lidar_"):
            return LidarPoints(np.full((5, 3), number, dtype=np.float32), np.zeros(5, dtype=np.uint8))
        if channel == "gripper_imu":
            # Level, accelerating to the right (x in the optical frame), with the reading number as its rate of turn.
            return ImuSample(0.0, np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, number]), LEVEL_OPTICAL_ORIENTATION)
        image = np.zeros((4, 6, 3), dtype=np.uint8)
        image[0, 0] = 255  # Marks the top left corner, to tell rotations apart.
        if channel in self.compressed:
            jpeg = cv2.imencode(".jpg", image)[1].ravel()
            return SimpleNamespace(image=jpeg, frame_number=number, is_compressed=lambda: True)
        return SimpleNamespace(image=image, frame_number=number, is_compressed=lambda: False)

    def _close_device(self):
        pass


@pytest.fixture
def status_publisher(monkeypatch, tmp_path):
    """Stands in for the Stretch Body Server, on a socket of its own."""
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_STATUS", str(tmp_path / "status"))
    context = zmq.Context()
    publisher = context.socket(zmq.PUB)
    publisher.bind(f"ipc://{tmp_path / 'status'}")
    stop = threading.Event()

    def publish():
        while not stop.wait(0.01):
            now = time.time()
            publisher.send_pyobj({"lift": {"pos": now, "timestamp_pc": now}, "end_of_arm": {}})

    thread = threading.Thread(target=publish)
    thread.start()
    yield
    stop.set()
    thread.join()
    context.destroy(linger=0)


@pytest.fixture
def sources(status_publisher):
    return {
        "head": FakeSource("head", ["head_left", "head_right"], ["head_center"]),
        "gripper": FakeSource("gripper", ["gripper_left", "gripper_right", "gripper_depth", "gripper_imu"]),
        "lidar_left": FakeSource("left lidar", ["lidar_left"], rate_hz=25.0),
        "lidar_right": FakeSource("right lidar", ["lidar_right"], rate_hz=25.0),
    }


@pytest.fixture
def start_server(monkeypatch, tmp_path, sources):
    """Starts a sensor server on sockets of its own. Pass `host` to also listen on TCP, and `idle_close_s` to
    close devices sooner than the default."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_SENSORS", str(tmp_path / "sensors"))
    monkeypatch.setattr("stretch4_body.core.client_server.TCP_PORT_SENSORS", port)
    started = []

    def start(host=None, idle_close_s=hub_module.IDLE_CLOSE_S):
        server = SensorServer(host=host, hub=SensorHub(sources, idle_close_s=idle_close_s))
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        started.append((server, thread))

    yield start
    for server, thread in started:
        server.stop()
        thread.join()


@pytest.fixture
def client(start_server):
    start_server()
    with SensorClient() as client:
        yield client


# ------------------------------------------------------------------- matching


def samples(*timestamps):
    return [Sample(timestamp, None) for timestamp in timestamps]


def chosen_timestamps(selection):
    return {channel: sample.timestamp for channel, sample in selection[1].items()}


def test_select_synced_matches_the_nearest_frames():
    camera, lidar = samples(0.97, 1.00, 1.03, 1.06), samples(0.91, 1.01)
    selection = select_synced({"camera": camera, "lidar": lidar}, after={})
    assert selection[0] == 1.01
    assert chosen_timestamps(selection) == {"camera": 1.00, "lidar": 1.01}


def test_select_synced_waits_for_every_channel_and_never_repeats():
    history = {"camera": samples(1.00, 1.03, 1.06), "lidar": samples(1.01)}
    assert select_synced({**history, "lidar": []}, after={}) is None
    assert select_synced(history, after={"camera": 1.00, "lidar": 1.01}) is None
    history["lidar"] += samples(1.05)
    assert chosen_timestamps(select_synced(history, after={"camera": 1.00, "lidar": 1.01})) == {"camera": 1.06, "lidar": 1.05}


def test_select_synced_rejects_frames_that_are_too_far_apart():
    assert select_synced({"camera": samples(1.0), "lidar": samples(2.0)}, after={}) is None


def test_to_monotonic_accepts_either_clock():
    now = time.monotonic()
    assert to_monotonic(now) == now
    assert to_monotonic(time.time()) == pytest.approx(time.monotonic(), abs=0.01)


@pytest.mark.parametrize("clock_error", [0.0, -1234.5])
def test_lidar_clock_with_and_without_ptp(clock_error):
    clock = LidarClock()
    for start in time.time() + np.arange(10) * 0.1:
        latency = 0.003 if start % 0.2 < 0.1 else 0.030
        midpoint = clock.sweep_midpoint(start + clock_error, start + 0.1 + clock_error, start + 0.1 + latency)
    assert midpoint + system_clock_offset() == pytest.approx(start + 0.05, abs=0.04)


# ----------------------------------------------------------------- generators


def test_creating_streams_opens_nothing(client, sources):
    client.camera_left()
    time.sleep(0.05)
    assert not any(source.opened_with for source in sources.values())


def test_zipped_streams_are_in_lockstep_with_joint_states(client, sources):
    streams = client.camera_left(), client.camera_gripper_right(), client.lidar_both()
    last = [0.0] * 3
    for left, gripper, lidar in itertools.islice(zip(*streams), 10):
        frames = left, gripper, lidar
        assert len({frame.sync_id for frame in frames}) == 1
        assert max(frame.timestamp for frame in frames) - min(frame.timestamp for frame in frames) < 0.05
        assert all(frame.timestamp > previous for frame, previous in zip(frames, last))
        last = [frame.timestamp for frame in frames]
        # The fake server publishes the time as the lift position.
        assert left.joint_states["lift"]["pos"] == pytest.approx(left.timestamp - left.sync_offset_s, abs=0.03)
        assert left.data.image.shape == (6, 4, 3)  # Rotated upright.
        assert left.data.image_raw.shape == (4, 6, 3)


def test_joint_states_are_a_copy(client):
    left, right = next(zip(client.camera_left(), client.camera_right()))
    left.joint_states["lift"]["pos"] = None
    assert right.joint_states["lift"]["pos"] is not None


def test_unsynced_streams_run_at_their_own_rate(client):
    camera, lidar = client.camera_left(sync=False), client.lidar_left()
    next(lidar)
    next(camera)
    started = time.monotonic()
    for _ in range(20):
        next(camera)
    assert time.monotonic() - started < 0.6  # 20 frames would take 0.8 s at the lidar's rate.


def test_center_camera_is_only_opened_when_requested(client, sources):
    left = client.camera_left()
    next(left)
    center = client.camera_center()
    next(center)
    next(left)
    assert sources["head"].opened_with == [{"head_left", "head_right"}, {"head_left", "head_right", "head_center"}]


def test_streams_created_together_open_the_head_once(client, sources):
    next(zip(client.camera_left(), client.camera_center(sync=False)))
    assert sources["head"].opened_with == [{"head_left", "head_right", "head_center"}]


def test_a_new_stream_does_not_get_an_old_frame(client):
    numbers = [next(client.camera_left()).data.frame_number for _ in range(5)]
    assert len(set(numbers)) == 5


def test_device_closes_once_unused(start_server, sources):
    start_server(idle_close_s=0.1)
    with SensorClient() as client:
        stream = client.camera_left()
        next(stream)
        time.sleep(0.3)
        assert sources["head"].running  # Still requested, even though nothing is reading it.
        stream.close()
        assert list(stream) == []
        time.sleep(0.3)
        assert not sources["head"].running


def test_device_stays_open_for_a_while_after_its_last_stream(start_server, sources):
    start_server(idle_close_s=1.0)
    with SensorClient() as client:
        stream = client.camera_left()
        next(stream)
        stream.close()
        time.sleep(0.4)
        assert sources["head"].running
        opened = len(sources["head"].opened_with)
        next(client.camera_left())
        assert len(sources["head"].opened_with) == opened  # Reused rather than reopened.


def test_garbage_collected_stream_is_released(client):
    next(client.camera_left())
    assert client._specs() == []


def test_device_error_is_raised_and_then_recovers(client, sources):
    stream = client.camera_left()
    next(stream)
    sources["head"].fail_with = OSError("unplugged")
    with pytest.raises(SensorError, match="unplugged"):
        for _ in stream:
            pass
    sources["head"].fail_with = None
    next(stream)


def test_timeout_names_the_silent_sensor(client, sources):
    streams = client.camera_left(timeout=0.2), client.lidar_left(timeout=0.2)
    next(zip(*streams))
    sources["lidar_left"].frozen = True
    with pytest.raises(SensorTimeoutError, match="lidar_left"):
        for _ in zip(*streams):
            pass


def test_missing_joint_states_are_reported(start_server, monkeypatch, tmp_path):
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_STATUS", str(tmp_path / "nobody"))
    start_server()
    with SensorClient() as client, pytest.raises(SensorTimeoutError, match="Stretch Body Server"):
        next(client.camera_left(timeout=0.2))


def test_stop_ends_streams_and_allows_new_ones(client):
    stream = client.camera_left()
    next(stream)
    client.stop()
    assert list(stream) == []
    next(client.camera_left())


def test_stream_waiting_in_another_thread_ends_on_stop(client, sources):
    stream = client.camera_left()
    next(stream)
    sources["head"].frozen = True
    collected = []
    thread = threading.Thread(target=lambda: collected.extend(stream))
    thread.start()
    time.sleep(0.1)
    client.stop()
    thread.join(timeout=2.0)
    assert not thread.is_alive()


def test_clients_share_a_sensor(client, sources):
    with SensorClient() as other:
        for ours, theirs in itertools.islice(zip(client.camera_left(), other.camera_left()), 5):
            assert abs(ours.timestamp - theirs.timestamp) < 0.1
    assert len(sources["head"].opened_with) == 1
    next(client.camera_left())  # The other client leaving does not take the sensor with it.


def test_imu_is_in_gripper_axes(client):
    imu = next(client.imu_gripper()).data
    assert imu.linear_acceleration == pytest.approx([0.0, -1.0, 0.0])  # Right is -y.
    assert imu.gravity == pytest.approx([0.0, 0.0, 9.80665], abs=1e-6)
    assert imu.orientation[:2] == pytest.approx([0.0, 0.0], abs=1e-6)  # Level, so only heading is left.
    assert len(imu.history.timestamps) == 1


def test_imu_history_has_no_gaps_even_when_frames_are_skipped(client):
    stream = client.imu_gripper()
    numbers = []
    for frame in itertools.islice(stream, 6):
        assert frame.data.timestamp == frame.data.history.timestamps[-1] == frame.timestamp
        numbers += frame.data.history.angular_velocity[:, 0].tolist()  # Forward is the optical z axis.
        time.sleep(0.1)
    assert numbers == list(range(int(numbers[0]), int(numbers[-1]) + 1))
    assert len(numbers) > 20


def test_new_imu_stream_has_no_history(client):
    next(client.imu_gripper())
    time.sleep(1.2)  # Longer than sets are fetched ahead for.
    assert len(next(client.imu_gripper()).data.history.timestamps) == 1


# ---------------------------------------------------------------- cameras


def test_left_right_and_center_together(client, sources):
    pairs = client.camera_left_right()
    triples = client.camera_left_right_center()
    pair, triple = next(pairs), next(triples)
    assert isinstance(pair.data, SyncedImageFrame) and pair.stream == "camera_left_right"
    assert pair.data.left.image.shape == (6, 4, 3) and pair.data.right.camera == "head_right"
    assert pair.data.center is None
    assert triple.data.center.camera == "head_center" and triple.sync_id == pair.sync_id
    assert sources["head"].opened_with == [{"head_left", "head_right", "head_center"}]


def test_compressed_streams_are_named_after_their_method(client):
    frame = next(client.camera_left_compressed())
    assert frame.stream == "camera_left_compressed" and frame.data.image.shape == (6, 4, 3)


def test_camera_is_opened_with_its_configuration(client, sources):
    next(client.camera_left(config=RGBCameras.head_left.config_with(fps=15)))
    assert json.loads(sources["head"].configs_opened_with[-1]["head_left"])["fps"] == 15


def test_default_configuration_given_or_not_is_the_same(client, sources, start_server):
    with SensorClient() as other:
        next(client.camera_left(config=RGBCameras.head_left_compressed.config))
        next(other.camera_left())
    assert len(sources["head"].opened_with) == 1


def test_another_configuration_waits_until_the_camera_is_free(client, sources):
    with SensorClient() as other:
        stream = other.camera_left(config=RGBCameras.head_left.config_with(fps=15))
        next(stream)
        with pytest.raises(SensorError, match="fps 30 instead of 15"):
            next(client.camera_left())
        stream.close()
        time.sleep(0.5)  # The other client lets go of the camera in the background.
        assert next(client.camera_left()).data.image.shape == (6, 4, 3)
    assert len(sources["head"].opened_with) == 2
    assert json.loads(sources["head"].configs_opened_with[-1]["head_left"])["fps"] == 30


def test_streams_of_one_client_cannot_disagree_on_a_configuration(client):
    left = client.camera_left(config=RGBCameras.head_left.config_with(fps=15))
    pair = client.camera_left_right()
    with pytest.raises(SensorError, match="different configurations"):
        next(zip(left, pair))


def test_configuration_must_fit_the_stream(client):
    with pytest.raises(ValueError, match="cannot be used with camera_left"):
        client.camera_left(config=RGBCameras.head_right.config)
    with pytest.raises(ValueError, match="is for head_right"):
        client.camera_left_right(configs={RGBCameras.head_left: RGBCameras.head_right.config})


def test_cameras_are_captured_raw_unless_a_stream_wants_jpeg(client, sources):
    frame = next(client.camera_left(is_run_pipeline=False))
    assert frame.data.image.shape == (4, 6, 3)
    assert sources["head"].jpeg_opened_with == [{}]


def test_compressed_stream_gets_jpeg_from_the_camera(client, sources):
    frame = next(client.camera_left_compressed(is_run_pipeline=False))
    assert frame.data.is_compressed() and frame.data.image.ndim == 1
    # Only the camera that was asked for is compressed. The other head camera stays raw.
    assert sources["head"].jpeg_opened_with == [{"head_left": Jpeg(is_lossless=False, quality=90)}]


def test_jpeg_takes_priority_and_raw_returns_once_no_stream_wants_jpeg(client, sources):
    raw = client.camera_left(is_run_pipeline=False)
    next(raw)
    with SensorClient() as other:
        compressed = other.camera_left_compressed(is_run_pipeline=False)
        assert next(compressed).data.is_compressed()
        assert set(sources["head"].jpeg_opened_with[-1]) == {"head_left"}
        frame = next(raw)  # Decoded from the JPEG the other program asked for.
        assert not frame.data.is_compressed() and frame.data.image.shape == (4, 6, 3)
        compressed.close()
        time.sleep(0.5)  # The other client lets go of the camera in the background.
        next(raw)
    assert sources["head"].jpeg_opened_with == [{}, {"head_left": Jpeg(False, 90)}, {}]


def test_raw_and_compressed_streams_of_one_client_share_the_jpeg(client, sources):
    raw, compressed = next(zip(client.camera_left(is_run_pipeline=False), client.camera_left_compressed(is_run_pipeline=False)))
    assert raw.data.image.shape == (4, 6, 3) and compressed.data.image.ndim == 1
    assert raw.stream == "camera_left" and compressed.stream == "camera_left_compressed"
    assert len(sources["head"].opened_with) == 1


def test_best_jpeg_quality_wins(client, sources):
    with SensorClient() as other:
        low = client.camera_left_compressed(config=RGBCameras.head_left.config_with(jpeg_quality=70))
        next(low)
        high = other.camera_left_compressed(config=RGBCameras.head_left.config_with(jpeg_quality=95))
        next(high)
        # A raw stream's JPEG settings are not used, since it did not ask for JPEG.
        next(other.camera_left(config=RGBCameras.head_left.config_with(is_lossless=True)))
        assert sources["head"].jpeg_opened_with == [{"head_left": Jpeg(False, 70)}, {"head_left": Jpeg(False, 95)}]
        high.close()
        time.sleep(0.5)  # The other client lets go of the camera in the background.
        next(low)
    assert sources["head"].jpeg_opened_with[-1] == {"head_left": Jpeg(False, 70)}


def test_streams_may_differ_in_what_is_done_on_the_computer(client, sources):
    with SensorClient() as other:
        unrotated = client.camera_left(config=RGBCameras.head_left.config_with(rotate_number_of_times=0))
        assert next(unrotated).data.image.shape == (4, 6, 3)
        assert next(other.camera_left()).data.image.shape == (6, 4, 3)
        assert next(other.camera_left(is_rotate=False)).data.image.shape == (4, 6, 3)
        assert next(unrotated).data.image.shape == (4, 6, 3)
    assert len(sources["head"].opened_with) == 1


def test_streams_of_one_client_may_differ_in_rotation(client, sources):
    unrotated = client.camera_left(config=RGBCameras.head_left.config_with(rotate_number_of_times=0))
    turned = client.camera_left(config=RGBCameras.head_left.config_with(rotate_number_of_times=2))
    for first, second, default in itertools.islice(zip(unrotated, turned, client.camera_left()), 3):
        assert first.sync_id == second.sync_id == default.sync_id
        assert first.data.image.shape == second.data.image.shape == (4, 6, 3)
        assert first.data.image[0, 0, 0] == 255  # As captured.
        assert second.data.image[-1, -1, 0] == 255  # Half a turn.
        assert default.data.image.shape == (6, 4, 3) and default.data.image[-1, 0, 0] == 255  # A quarter turn.
    assert len(sources["head"].opened_with) == 1


def test_compression_round_trips_and_defaults_to_raw():
    spec = StreamSpec(SensorStreams.camera_left, is_compressed=True)
    assert StreamSpec.from_dict(spec.to_dict()) == spec
    old = {"name": "camera_left", "lidars": [], "configs": []}  # From a client that predates compression.
    assert not StreamSpec.from_dict(old).is_compressed
    with pytest.raises(ValueError, match="no camera to compress"):
        StreamSpec(SensorStreams.lidar_left, is_compressed=True)


def _image_payload(camera="head_left", shape=(100, 200), is_compressed=True):
    image = np.random.default_rng(0).integers(0, 255, (*shape, 3), dtype=np.uint8)
    pixels = cv2.imencode(".jpg", image)[1].ravel() if is_compressed else image
    return {"kind": "image", "image": {"camera": camera, "timestamp": 1.0, "frame_number": 7, "pixels": pixels,
                                       "is_compressed": is_compressed, "rotate_k": 1}}


def test_compressed_without_pipeline_keeps_the_jpeg():
    payload = _image_payload()
    frame = ImageDecoder(ImageOptions(is_compressed=True, is_run_pipeline=False))(payload, {})
    assert frame.is_compressed() and frame.image.ndim == 1
    assert frame.uncompress().shape == (100, 200, 3) and not frame.is_compressed()
    unrotated = ImageDecoder(ImageOptions(is_run_pipeline=False))(payload, {})
    assert not unrotated.is_compressed() and unrotated.image.shape == (100, 200, 3)


class CountPixels(AIModelWrapper):
    def name(self):
        return "count"

    def run_model(self, color_image):
        return color_image.shape[0] * color_image.shape[1]


def test_processing_is_the_same_as_in_stream_functions():
    frame = ImageDecoder(ImageOptions(is_crop=True, ai_models_to_use=(CountPixels(),)))(_image_payload(), {})
    # Rotated to 200x100, then 20% off the left, 10% off the right, 20% off the top and 10% off the bottom.
    assert frame.image.shape == (140, 70, 3) and frame.image_raw.shape == (100, 200, 3)
    assert frame.ai_model_results == [140 * 70]


def test_center_is_not_cropped_with_the_others():
    payload = {"kind": "images", "images": [_image_payload(camera)["image"]
                                            for camera in ("head_left", "head_right", "head_center")]}
    frames = ImageDecoder(ImageOptions(is_crop=True))(payload, {})
    assert frames.left.image.shape == (140, 70, 3) and frames.center.image.shape == (200, 100, 3)


def test_rgbd_needs_a_lidar(client):
    with pytest.raises(ValueError):
        client.rgbd_left(use_left_lidar=False, use_right_lidar=False)


@pytest.fixture
def head_rgbd_as_image(monkeypatch):
    """Head RGB-D payloads without the calibration they need, which the fake devices do not have: just the image."""
    def image_only(builder, spec, by_name, clock_offset, points_base):
        camera = spec.stream.channels[0]
        return {"kind": "image", "image": builder._image(camera, by_name[camera], clock_offset, spec)}

    monkeypatch.setattr(payloads.PayloadBuilder, "_head_rgbd", image_only)
    monkeypatch.setattr(payloads.PayloadBuilder, "merge_clouds", lambda builder, lidars, spec, samples: None)


def test_rgbd_uses_a_camera_as_another_program_opened_it(client, sources, head_rgbd_as_image):
    with SensorClient() as other:
        camera = other.camera_left(config=RGBCameras.head_left.config_with(fps=15))
        next(camera)
        next(client.rgbd_left())
        next(camera)
    assert len(sources["head"].opened_with) == 1


@pytest.mark.parametrize("sync", [True, False])
def test_rgbd_uses_a_camera_as_the_same_client_opened_it(client, sources, head_rgbd_as_image, sync):
    camera = client.camera_left(config=RGBCameras.head_left.config_with(fps=15))
    next(camera)
    rgbd = client.rgbd_left(sync=sync)
    for _ in range(3):
        next(rgbd)
        next(camera)
    assert len(sources["head"].opened_with) == 1


def test_rgbd_with_a_configuration_of_its_own_needs_it(client, head_rgbd_as_image):
    with SensorClient() as other:
        next(other.camera_left(config=RGBCameras.head_left.config_with(fps=15)))
        with pytest.raises(SensorError, match="fps 30 instead of 15"):
            next(client.rgbd_left(config=RGBCameras.head_left.config))


def test_rgbd_does_not_hold_a_camera_to_its_default_configuration(client, sources, head_rgbd_as_image):
    rgbd = client.rgbd_left()
    next(rgbd)
    with SensorClient() as other:
        next(other.camera_left(config=RGBCameras.head_left.config_with(fps=15)))
        next(rgbd)
    assert json.loads(sources["head"].configs_opened_with[-1]["head_left"])["fps"] == 15


def test_robot_client_has_sensors_for_its_address():
    robot = RobotClient(ip_address="192.0.2.1")
    assert robot.sensors.ip_address == "192.0.2.1"
    robot.stop()
    assert RobotClient().sensors.ip_address is None


def test_extract_joint_states_flattens_the_tool():
    joints = extract_joint_states({
        "lift": {"pos": 0.5, "vel": 0.0, "motor": {}},
        "end_of_arm": {"wrist_yaw": {"pos": 1.0, "effort": 2.0, "temp": 30}, "parallel_gripper": {"pos": 0.1, "pos_mm": 40.0},
                       "is_homed": True},
        "omnibase": {"x": 1.0, "wheel_0": {}},
    })
    assert joints == {"lift": {"pos": 0.5, "vel": 0.0}, "wrist_yaw": {"pos": 1.0, "effort": 2.0},
                      "parallel_gripper": {"pos": 0.1, "pos_mm": 40.0}, "omnibase": {"x": 1.0}}


# -------------------------------------------------------------------- network


def test_wire_round_trip_sends_shared_arrays_once():
    image = np.arange(12, dtype=np.uint8).reshape(3, 4)
    message = {"a": image, "b": [image, {"c": np.zeros((0, 3), np.float32)}], "d": np.float64(1.5), "e": None}
    frames = pack(message)
    assert len(frames) == 3  # The header, the image, and the empty array.
    decoded = unpack([bytes(frame) for frame in frames])
    assert np.array_equal(decoded["a"], image) and decoded["b"][0] is decoded["a"]
    assert decoded["b"][1]["c"].shape == (0, 3)
    assert decoded["d"] == 1.5 and decoded["e"] is None


def test_streams_over_the_network(start_server, sources):
    start_server(host="127.0.0.1")
    with SensorClient("127.0.0.1") as client:
        streams = client.camera_left(), client.camera_gripper_depth(), client.lidar_both(), client.imu_gripper()
        last = 0.0
        for left, depth, lidar, imu in itertools.islice(zip(*streams), 10):
            assert left.sync_id == depth.sync_id == lidar.sync_id == imu.sync_id
            assert left.timestamp > last
            last = left.timestamp
            assert left.data.image.shape == (6, 4, 3)
            assert lidar.data.left.points.shape == (5, 3)
            assert "lift" in left.joint_states
    # Raw images would not fit through the network.
    assert set(sources["head"].jpeg_opened_with[-1]) == {"head_left"}


def test_network_access_is_off_by_default(start_server, monkeypatch):
    monkeypatch.setattr(server_connection, "SERVER_SILENCE_S", 0.3)
    start_server()
    with SensorClient("127.0.0.1") as client, pytest.raises(SensorConnectionError, match="enable_network_access"):
        next(client.camera_left())


def test_sensors_close_when_the_client_leaves(start_server, sources):
    start_server(idle_close_s=0.1)
    with SensorClient() as other:
        next(other.camera_left())
        assert sources["head"].running
    time.sleep(0.5)
    assert not sources["head"].running


def test_no_server(monkeypatch, tmp_path):
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_SENSORS", str(tmp_path / "nobody"))
    monkeypatch.setattr(server_connection, "SERVER_SILENCE_S", 0.2)
    with SensorClient() as client, pytest.raises(SensorConnectionError, match="stretch_body_server --status"):
        next(client.camera_left())


def test_server_survives_garbage(client, tmp_path):
    context = zmq.Context()
    dealer = context.socket(zmq.DEALER)
    dealer.connect(f"ipc://{tmp_path / 'sensors'}")
    dealer.send_multipart([b"not json"])
    assert dealer.poll(2000)
    assert unpack(dealer.recv_multipart())["kind"] == "error"
    context.destroy(linger=0)
    next(client.camera_left())


def test_sensor_process_is_restarted_if_it_crashes(monkeypatch):
    monkeypatch.setattr(sensor_server_module, "RESTART_DELAY_S", 0.05)
    commands = []

    def launch(self):
        commands.append("exit 1" if not commands else "exec sleep 60")
        self._process = sensor_server_module.subprocess.Popen(["sh", "-c", commands[-1]])

    monkeypatch.setattr(SensorServerProcess, "_launch", launch)
    process = SensorServerProcess(host=None)
    process.start()
    time.sleep(0.5)
    assert len(commands) == 2
    running = process._process
    process.stop()
    assert running.poll() is not None
    time.sleep(0.2)
    assert len(commands) == 2  # Stopping it on purpose does not bring it back.


def test_status_lists_open_devices_and_the_clients_using_them(start_server, sources):
    start_server(idle_close_s=5.0)
    query = server_connection.SensorStatusQuery()
    try:
        with SensorClient() as client:
            camera, lidars = client.camera_left(), client.lidar_both()
            next(zip(camera, lidars))
            status = query.fetch()
            assert status["responding"] and status["num_clients"] == 1
            assert status["devices"]["head"] == {"open": True, "channels": "head_left, head_right", "in_use": True}
            assert status["devices"]["gripper"] == {"open": False, "channels": "", "in_use": False}
            (details,) = status["clients"].values()
            assert details["pid"] == os.getpid() and details["host"] == socket.gethostname()
            assert details["streams"] == "camera_left, lidar_both"

            camera.close()
            lidars.close()
            time.sleep(0.2)  # For the lease to reach the server.
            status = query.fetch()
            assert status["num_clients"] == 0
            assert not status["devices"]["head"]["in_use"]
            assert 0.0 < status["devices"]["head"]["closes_in_s"] <= 5.0  # Kept open for a while.
    finally:
        query.close()


def test_status_shows_which_cameras_are_jpeg(client, start_server):
    next(client.camera_left_compressed())
    query = server_connection.SensorStatusQuery()
    try:
        status = query.fetch()
        assert status["devices"]["head"]["jpeg"] == "head_left (quality 90)"
        (details,) = status["clients"].values()
        assert details["streams"] == "camera_left_compressed"
    finally:
        query.close()


def test_status_names_the_lidar_of_a_head_rgbd_stream(client, start_server):
    rgbd = client.rgbd_left(use_right_lidar=False)  # Leased, though not read: fake images make no RGB-D.
    next(client.lidar_left(sync=False))
    query = server_connection.SensorStatusQuery()
    try:
        (details,) = query.fetch()["clients"].values()
        assert details["streams"] == "rgbd_left (left lidar), lidar_left"
        rgbd.close()
    finally:
        query.close()


def test_status_of_a_client_that_sends_no_details(client, tmp_path):
    context = zmq.Context()
    dealer = context.socket(zmq.DEALER)
    dealer.connect(f"ipc://{tmp_path / 'sensors'}")
    dealer.send_multipart(pack({"version": server_connection.PROTOCOL_VERSION, "kind": "lease", "owner": "old",
                                "streams": [{"name": "lidar_left", "lidars": []}]}))
    query = server_connection.SensorStatusQuery()
    try:
        for _ in range(20):
            status = query.fetch()
            if "old" in status["clients"]:
                break
        assert status["clients"]["old"] == {"program": "unknown", "pid": -1, "host": "unknown", "streams": "lidar_left"}
    finally:
        query.close()
        context.destroy(linger=0)


def test_status_query_without_a_server(monkeypatch, tmp_path):
    monkeypatch.setattr("stretch4_body.core.client_server.PORT_SENSORS", str(tmp_path / "nobody"))
    query = server_connection.SensorStatusQuery()
    try:
        assert query.fetch(timeout_s=0.1) is None
    finally:
        query.close()


def test_sensor_process_reports_the_status_of_its_server(start_server, monkeypatch):
    monkeypatch.setattr(sensor_server_module, "STATUS_PERIOD_S", 0.05)
    monkeypatch.setattr(SensorServerProcess, "_launch", lambda self: setattr(
        self, "_process", sensor_server_module.subprocess.Popen(["sleep", "60"])))
    process = SensorServerProcess(host=None)
    assert not process.status["responding"]
    start_server()
    process.start()
    try:
        deadline = time.monotonic() + 2.0
        while not process.status["responding"] and time.monotonic() < deadline:
            time.sleep(0.05)
        assert process.status["responding"]
    finally:
        process.stop()
    assert not process.status["responding"]


def test_release_closes_unused_sensors_right_away(start_server, sources):
    start_server(idle_close_s=60.0)
    query = server_connection.SensorStatusQuery()
    try:
        with SensorClient() as client:
            stream, lidar = client.camera_left(), client.lidar_left()
            next(zip(stream, lidar))
            lidar.close()
            time.sleep(0.2)  # For the lease to reach the server.
            assert query.release() == {"released": ["lidar_left"], "in_use": {
                "head": [f"{server_connection.client_details()['program']} (pid {os.getpid()} on {socket.gethostname()})"]}}
            assert sources["head"].running and not sources["lidar_left"].running

            stream.close()
            time.sleep(0.2)  # For the lease to reach the server.
            assert query.release() == {"released": ["head"], "in_use": {}}
            assert not sources["head"].running
            assert query.release() == {"released": [], "in_use": {}}

            # Streaming again opens it again. The first frame may be one the client read ahead before the release.
            frames = list(itertools.islice(client.camera_left(), 3))
            assert frames[-1].data.image.shape == (6, 4, 3)
            assert len(sources["head"].opened_with) == 2
    finally:
        query.close()


def test_body_server_prints_what_was_released(capsys):
    from stretch4_body.tools.stretch_body_server import print_release_result

    assert print_release_result({"released": ["head", "lidar_left"], "in_use": {}})
    assert "Released: head, lidar_left." in capsys.readouterr().out
    assert not print_release_result({"released": [], "in_use": {"gripper": ["demo.py (pid 1234 on robot)"]}})
    assert "Left open, since it is being streamed: gripper, by demo.py (pid 1234 on robot)." in capsys.readouterr().out
    assert print_release_result({"released": [], "in_use": {}})
    assert "No sensors were open." in capsys.readouterr().out
    assert not print_release_result(None)
    assert "not responding" in capsys.readouterr().out


def test_body_server_prints_the_sensor_status(capsys):
    from stretch4_body.tools.stretch_body_server import print_sensor_status

    print_sensor_status({
        "responding": True, "num_clients": 1,
        "devices": {"head": {"open": True, "channels": "head_left, head_right", "in_use": False, "closes_in_s": 42.0,
                             "jpeg": "head_left (quality 90)"},
                    "gripper": {"open": False, "channels": "", "in_use": False}},
        "clients": {"3f2a9c1b": {"program": "demo.py", "pid": 1234, "host": "robot", "streams": "lidar_both"}},
    })
    printed = capsys.readouterr().out
    assert "open (head_left, head_right), JPEG: head_left (quality 90), unused, closes in 42 s" in printed
    assert "3f2a9c1b  demo.py (pid 1234 on robot): lidar_both" in printed

    print_sensor_status({"responding": False, "num_clients": 0, "devices": {}, "clients": {}})
    assert "not responding" in capsys.readouterr().out
