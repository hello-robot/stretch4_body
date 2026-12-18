"""Turns the raw frames of a synchronized set into what each stream delivers.

This happens in two steps. `PayloadBuilder` runs on the robot, where the calibration is, and makes a
compact payload that can cross the network. `decode_payload()` runs wherever the user's code is and
turns the payload into a frame.
"""
import json
import threading
from concurrent.futures import Future
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import cv2
import numpy as np
from scipy.constants import g as STANDARD_GRAVITY
from scipy.spatial.transform import Rotation

from stretch4_body.subsystem.sensors.frames import (
    ImageFrame,
    ImuFrame,
    ImuHistory,
    LidarFrame,
    RGBDFrame,
    SyncedImageFrame,
    SyncedLidarFrame,
)
from stretch4_body.subsystem.sensors.streams import ROS_PREFIX, SensorStreams, StreamSpec
from stretch4_body.subsystem.sensors.sync import Sample

if TYPE_CHECKING:
    from stretch4_body.subsystem.cameras.controllers.camera_pipeline_controller import RGBPipelineController
    from stretch4_body.subsystem.cameras.detectors.detector_ai_models import AIModelWrapper


OPTICAL_TO_GRIPPER = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
"""Optical axes (x right, y down, z forward) to gripper axes (x forward, y left, z up)."""


class PayloadBuilder:
    """Builds payloads on the robot. Calibration is loaded the first time a stream needs it."""

    def __init__(self):
        self._calibration_lock = threading.Lock()
        """Payloads are built in parallel, and generating the URDF is not thread-safe."""
        self._urdf: str | None = None
        self._lidar_transforms: dict[str, np.ndarray] = {}
        self._camera_models: dict[str, dict] = {}

    def merge_clouds(self, lidars: tuple[str, ...], spec: StreamSpec, samples: dict[str, Sample]) -> np.ndarray:
        """The points of `lidars` in the base frame, without the ones that had no return."""
        from stretch4_body.subsystem.cameras.emulated_rgbd import transform_points

        by_name = _by_name(spec, samples)
        clouds = []
        for side in lidars:
            points = by_name[f"lidar_{side}"].data.points
            has_return = (points[:, 0] != 0.0) | (points[:, 1] != 0.0) | (points[:, 2] != 0.0)
            clouds.append(transform_points(points[has_return], self._lidar_to_base(side)))
        return np.vstack(clouds)

    def build(self, spec: StreamSpec, samples: dict[str, Sample], clock_offset: float,
              clouds: dict[tuple[str, ...], Future], histories: dict[str, list[Sample]]) -> dict:
        """`clouds` has the result of `merge_clouds()` for each combination of lidars in use. `histories` has every
        reading since the last set, for channels where the ones in between matter."""
        by_name = _by_name(spec, samples)

        if spec.stream.is_head_rgbd:
            return self._head_rgbd(spec, by_name, clock_offset, clouds[spec.lidars].result())
        if spec.stream.is_rgbd:
            camera = spec.stream.channels[0]
            return {
                "kind": "gripper_rgbd",
                "image": self._image(camera, by_name[camera], clock_offset, spec),
                "depth": self._depth(by_name["gripper_depth"]),
                **self._gripper_model(camera),
            }
        if spec.stream.is_lidar:
            return {"kind": "lidar", "frames": [
                {"lidar": name.removeprefix("lidar_"), "timestamp": sample.timestamp + clock_offset,
                 "points": sample.data.points, "intensity": sample.data.intensity}
                for name, sample in by_name.items()]}
        if spec.stream is SensorStreams.imu_gripper:
            readings = histories[spec.channels[0]]
            return {
                "kind": "imu",
                "timestamps": np.array([reading.timestamp + clock_offset for reading in readings]),
                "linear_acceleration": np.array([self._linear_acceleration(spec, reading.data) for reading in readings]),
                "angular_velocity": np.array([reading.data.angular_velocity for reading in readings]),
                "orientation": np.array([reading.data.orientation for reading in readings]),
            }
        if spec.stream is SensorStreams.camera_gripper_depth:
            sample = by_name["gripper_depth"]
            return {"kind": "depth", "camera": "gripper_depth", "timestamp": sample.timestamp + clock_offset,
                    "frame_number": sample.data.frame_number, "depth": self._depth(sample)}
        images = [self._image(camera, sample, clock_offset, spec) for camera, sample in by_name.items()]
        if len(images) == 1:
            return {"kind": "image", "image": images[0]}
        return {"kind": "images", "images": images}

    @staticmethod
    def _linear_acceleration(spec: StreamSpec, reading) -> np.ndarray:
        if not spec.use_ros:
            return reading.linear_acceleration
        # ROS messages include gravity (REP 145). The camera node adds it using this same orientation.
        return reading.linear_acceleration - _gravity(reading.orientation)

    @staticmethod
    def _image(camera: str, sample: Sample, clock_offset: float, spec: StreamSpec) -> dict:
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        config = spec.config_of(camera)
        rotate_k = (json.loads(config)["rotate_number_of_times"] if config is not None
                    else RGBCameras[camera].config.rotate_number_of_times)
        return {"camera": camera, "timestamp": sample.timestamp + clock_offset,
                "frame_number": sample.data.frame_number, "pixels": sample.data.image,
                "is_compressed": sample.data.is_compressed(), "rotate_k": rotate_k}

    @staticmethod
    def _depth(sample: Sample) -> np.ndarray:
        if sample.data.is_compressed():  # Over ROS 2, depth arrives as a PNG.
            from stretch_python_bridge import decode_compressed_depth
            return decode_compressed_depth(sample.data.image)
        return sample.data.image

    def _get_transform(self, frame_from: str, frame_to: str) -> np.ndarray:
        from stretch4_urdf import get_transform, get_urdf_from_robot_params

        if self._urdf is None:
            self._urdf = get_urdf_from_robot_params(apply_calibration=True)
        return get_transform(self._urdf, frame_from, frame_to)

    def _lidar_to_base(self, side: str) -> np.ndarray:
        with self._calibration_lock:
            if side not in self._lidar_transforms:
                self._lidar_transforms[side] = self._get_transform(f"lidar_{side}_link", "base_footprint")
            return self._lidar_transforms[side]

    def _head_model(self, camera: str) -> dict:
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        with self._calibration_lock:
            if camera not in self._camera_models:
                link = f"camera_{camera.removeprefix('head_')}_optical_link"
                self._camera_models[camera] = {
                    "calibration": RGBCameras[camera].load_calibration(),
                    "T_base_to_cam": np.linalg.inv(self._get_transform(link, "base_footprint")),
                    "T_base_link_to_footprint": self._get_transform("base_link", "base_footprint"),
                }
            return self._camera_models[camera]

    def _gripper_model(self, camera: str) -> dict:
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        with self._calibration_lock:
            if camera not in self._camera_models:
                calibration = RGBCameras[camera].load_calibration()
                # Depth is measured from the right camera, so for the left one it has to be moved over.
                frame = "gripper_{}_camera_color_optical_frame"
                self._camera_models[camera] = {
                    "camera_matrix": calibration.camera_matrix,
                    "distortion_coefficients": calibration.distortion_coefficients,
                    "is_fisheye": calibration.distortion_model.is_fisheye(),
                    "depth_camera_matrix": RGBCameras.gripper_right.load_calibration().camera_matrix,
                    "T_depth_to_cam": None if camera == "gripper_right" else self._get_transform(
                        frame.format("right"), frame.format("left")),
                }
            return self._camera_models[camera]

    def _head_rgbd(self, spec, by_name, clock_offset, points_base) -> dict:
        from stretch4_body.subsystem.cameras.emulated_rgbd import project_points_to_depth

        camera = spec.stream.channels[0]
        model = self._head_model(camera)
        calibration, T_base_to_cam = model["calibration"], model["T_base_to_cam"]
        projection = project_points_to_depth(
            points_base, T_base_to_cam, calibration, (calibration.height, calibration.width))
        # The depth image and camera-frame points are rebuilt from these, which is far less to send.
        return {
            "kind": "head_rgbd",
            "image": self._image(camera, by_name[camera], clock_offset, spec),
            "shape": [calibration.height, calibration.width],
            "rows": projection.rows.astype(np.uint16),
            "columns": projection.columns.astype(np.uint16),
            "points_base": projection.points_base,
            "camera_matrix": calibration.camera_matrix,
            "distortion_coefficients": calibration.distortion_coefficients,
            "is_fisheye": calibration.distortion_model.is_fisheye(),
            "T_base_to_cam": T_base_to_cam,
            "T_base_link_to_footprint": model["T_base_link_to_footprint"],
            "lidars": list(spec.lidars),
        }


def _by_name(spec: StreamSpec, samples: dict[str, Sample]) -> dict[str, Sample]:
    return {channel.removeprefix(ROS_PREFIX): samples[channel] for channel in spec.channels}


def compress_for_network(payload: dict) -> dict:
    """Encodes depth maps as PNG, which is lossless. Color is already JPEG."""
    if "depth" not in payload:
        return payload
    compressed = {key: value for key, value in payload.items() if key != "depth"}
    ok, png = cv2.imencode(".png", payload["depth"], [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not ok:
        raise RuntimeError("Could not compress a depth map.")
    compressed["depth_png"] = png.ravel()
    return compressed


def decode_payload(is_rotate: bool, payload: dict, decoded: dict[int, np.ndarray]) -> Any:
    """The frame a payload describes. `decoded` caches images between the streams of one set, so a camera
    used by both its image and RGB-D streams is only decompressed once."""
    kind = payload["kind"]
    if kind in ("image", "images"):
        return ImageDecoder(ImageOptions(is_rotate=is_rotate))(payload, decoded)
    if kind == "depth":
        depth = _depth_map(payload)
        raw = depth.view()
        raw.flags.writeable = False
        return ImageFrame(payload["camera"], payload["timestamp"], payload["frame_number"], depth.copy(), raw)
    if kind == "lidar":
        frames = {frame["lidar"]: LidarFrame(frame["lidar"], frame["timestamp"], np.array(frame["points"]),
                                             np.array(frame["intensity"])) for frame in payload["frames"]}
        if len(frames) == 1:
            return next(iter(frames.values()))
        return SyncedLidarFrame((frames["left"].timestamp + frames["right"].timestamp) / 2.0, **frames)
    if kind == "imu":
        return _decode_imu(payload)
    if kind == "head_rgbd":
        return _decode_head_rgbd(payload, is_rotate, decoded)
    if kind == "gripper_rgbd":
        return _decode_gripper_rgbd(payload, is_rotate, decoded)
    raise ValueError(f"Unknown sensor payload {kind!r}. Is stretch4_body up to date on both computers?")


def _gravity(orientation: np.ndarray) -> np.ndarray:
    """The reaction to gravity in the frame that `orientation` (or each row of it) describes."""
    return Rotation.from_quat(orientation).inv().apply([0.0, 0.0, STANDARD_GRAVITY])


def _decode_imu(payload: dict) -> ImuFrame:
    history = ImuHistory(
        timestamps=np.array(payload["timestamps"]),
        linear_acceleration=payload["linear_acceleration"] @ OPTICAL_TO_GRIPPER.T,
        angular_velocity=payload["angular_velocity"] @ OPTICAL_TO_GRIPPER.T,
        orientation=(Rotation.from_quat(payload["orientation"]) * Rotation.from_matrix(OPTICAL_TO_GRIPPER.T)).as_quat(),
    )
    return ImuFrame(
        timestamp=float(history.timestamps[-1]),
        linear_acceleration=history.linear_acceleration[-1].copy(),
        angular_velocity=history.angular_velocity[-1].copy(),
        orientation=history.orientation[-1].copy(),
        gravity=_gravity(history.orientation[-1]),
        history=history,
    )


def _decoded_pixels(payload: dict, decoded: dict[int, np.ndarray]) -> np.ndarray:
    """The image as the sensor captured it, read-only, and decoded only once for every stream of a set."""
    pixels = payload["pixels"]
    if id(pixels) not in decoded:
        raw = cv2.imdecode(np.asarray(pixels), cv2.IMREAD_COLOR) if payload["is_compressed"] else pixels.copy()
        if raw is None:
            raise RuntimeError(f"Could not decode an image from {payload['camera']}.")
        raw.flags.writeable = False
        decoded[id(pixels)] = raw
    return decoded[id(pixels)]


def _decode_image(payload: dict, is_rotate: bool, decoded: dict[int, np.ndarray]) -> ImageFrame:
    raw = _decoded_pixels(payload, decoded)
    image = np.rot90(raw, k=payload["rotate_k"]) if is_rotate else raw
    return ImageFrame(payload["camera"], payload["timestamp"], payload["frame_number"], image.copy(), raw)


def _still_compressed_image(payload: dict) -> ImageFrame:
    bitstream = np.array(payload["pixels"])
    raw = bitstream.view()
    raw.flags.writeable = False
    return ImageFrame(payload["camera"], payload["timestamp"], payload["frame_number"], bitstream, raw,
                      compression_format="jpeg")


@dataclass(frozen=True)
class ImageOptions:
    """What a camera stream does to each image. These are the options of the `stream_*_camera()` functions."""

    is_compressed: bool = False
    """Whether it is a `*_compressed()` stream. Those keep the JPEG bitstream when `is_run_pipeline` is False."""
    is_rotate: bool = True
    is_rectify: bool = False
    is_crop: bool = False
    ai_models_to_use: tuple["AIModelWrapper", ...] = ()
    detect_aruco_marker_size: float | None = None
    is_run_pipeline: bool = True
    """False delivers the image as captured, without any of the options above."""

    @property
    def needs_camera_pipeline(self) -> bool:
        """Whether an option needs `RGBPipelineController`, rather than just decoding and rotating."""
        return (self.is_rectify or self.is_crop or bool(self.ai_models_to_use)
                or self.detect_aruco_marker_size is not None)


class ImageDecoder:
    """Turns "image" and "images" payloads into the frames of a camera stream.

    Rectifying, cropping and detection run `RGBPipelineController.run_pipeline()`, the same code as in the
    `stream_*_camera()` functions. It imports `subsystem.cameras`, and rectifying and ArUco poses use the camera
    calibration in the fleet directory of the computer this runs on.
    """

    def __init__(self, options: ImageOptions):
        self.options = options
        self._pipelines: dict[str, "RGBPipelineController"] = {}

    def __call__(self, payload: dict, decoded: dict[int, np.ndarray]) -> ImageFrame | SyncedImageFrame:
        if payload["kind"] == "image":
            return self._frame(payload["image"], decoded, is_synced=False)
        frames = [self._frame(image, decoded, is_synced=True) for image in payload["images"]]
        left, right, *center = frames
        return SyncedImageFrame(timestamp=left.timestamp, left=left, right=right, center=center[0] if center else None)

    def _frame(self, payload: dict, decoded: dict[int, np.ndarray], is_synced: bool) -> ImageFrame:
        options = self.options
        if not options.is_run_pipeline:
            if options.is_compressed and payload["is_compressed"]:
                return _still_compressed_image(payload)
            return _decode_image(payload, is_rotate=False, decoded=decoded)
        if not options.needs_camera_pipeline:
            return _decode_image(payload, options.is_rotate, decoded)

        from stretch4_body.subsystem.cameras.models.image_frame import ImageFrame as CameraImageFrame

        raw = _decoded_pixels(payload, decoded)
        frame = CameraImageFrame(timestamp=payload["timestamp"], frame_number=payload["frame_number"], image=raw.copy())
        self._pipeline(payload["camera"], is_synced).run_pipeline(frame)
        return ImageFrame(payload["camera"], payload["timestamp"], payload["frame_number"],
                          np.ascontiguousarray(frame.image), raw, ai_model_results=frame.ai_model_results)

    def _pipeline(self, camera: str, is_synced: bool) -> "RGBPipelineController":
        """One per camera, since it keeps the camera's rectification maps."""
        if camera not in self._pipelines:
            from stretch4_body.subsystem.cameras.controllers.camera_pipeline_controller import RGBPipelineController
            from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

            camera_type = RGBCameras[camera]
            options = self.options
            self._pipelines[camera] = RGBPipelineController(
                camera_type=camera_type,
                recording_directory=None,
                show_image_in=None,
                is_rotate=options.is_rotate,
                is_rectify=options.is_rectify,
                # As in stream_left_right_center_camera(), which does not crop the center camera.
                is_crop=options.is_crop and not (is_synced and camera_type.is_center()),
                ai_models_to_use=list(options.ai_models_to_use),
                detect_aruco_marker_size=options.detect_aruco_marker_size,
                is_open_camera=False,
            )
        return self._pipelines[camera]


def _depth_map(payload: dict) -> np.ndarray:
    if "depth" in payload:
        return payload["depth"]
    return cv2.imdecode(np.asarray(payload["depth_png"]), cv2.IMREAD_UNCHANGED)


def _decode_head_rgbd(payload: dict, is_rotate: bool, decoded: dict[int, np.ndarray]) -> RGBDFrame:
    image_frame = _decode_image(payload["image"], is_rotate, decoded)
    shape = tuple(payload["shape"])
    if image_frame.image_raw.shape[:2] != shape:
        raise RuntimeError(f"{image_frame.camera} images are {image_frame.image_raw.shape[:2]}, but it was "
                           f"calibrated at {shape}. Depth can only be computed at the calibrated resolution.")
    rows, columns = payload["rows"].astype(np.intp), payload["columns"].astype(np.intp)
    points_base = np.array(payload["points_base"])
    T_base_to_cam = np.array(payload["T_base_to_cam"])
    points = _transform(points_base, T_base_to_cam)
    depth_image = np.zeros(shape, dtype=np.float32)
    depth_image[rows, columns] = points[:, 2]
    return RGBDFrame(
        camera=image_frame.camera,
        timestamp=image_frame.timestamp,
        image_frame=image_frame,
        depth_image=depth_image,
        pointcloud=points,
        pointcloud_colors=image_frame.image_raw[rows, columns][:, ::-1],  # BGR to RGB
        camera_matrix=np.array(payload["camera_matrix"]),
        distortion_coefficients=np.array(payload["distortion_coefficients"]),
        is_fisheye=payload["is_fisheye"],
        pointcloud_base=points_base,
        T_base_to_cam=T_base_to_cam,
        T_base_link_to_footprint=np.array(payload["T_base_link_to_footprint"]),
        lidars=tuple(payload["lidars"]),
    )


def _decode_gripper_rgbd(payload: dict, is_rotate: bool, decoded: dict[int, np.ndarray]) -> RGBDFrame:
    image_frame = _decode_image(payload["image"], is_rotate, decoded)
    depth_image = _depth_map(payload).astype(np.float32) / 1000.0
    camera_matrix = np.array(payload["camera_matrix"])

    rows, columns = np.nonzero(depth_image)
    points = _unproject(rows, columns, depth_image[rows, columns], np.asarray(payload["depth_camera_matrix"]))
    if payload["T_depth_to_cam"] is not None:
        points = _transform(points, payload["T_depth_to_cam"])
        rows, columns, points, depth_image = _project_nearest(points, camera_matrix, depth_image.shape)
    return RGBDFrame(
        camera=image_frame.camera,
        timestamp=image_frame.timestamp,
        image_frame=image_frame,
        depth_image=depth_image,
        pointcloud=points,
        pointcloud_colors=image_frame.image_raw[rows, columns][:, ::-1],  # BGR to RGB
        camera_matrix=camera_matrix,
        distortion_coefficients=np.array(payload["distortion_coefficients"]),
        is_fisheye=payload["is_fisheye"],
    )


def _transform(points: np.ndarray, T: np.ndarray) -> np.ndarray:
    # The same as emulated_rgbd.transform_points, which a computer without a fleet directory cannot import.
    if len(points) == 0:
        return points.copy()
    return cv2.transform(points.reshape(-1, 1, 3), np.array(T[:3], dtype=np.float64)).reshape(-1, 3)


def _unproject(rows, columns, z, camera_matrix) -> np.ndarray:
    x = (columns - camera_matrix[0, 2]) * z / camera_matrix[0, 0]
    y = (rows - camera_matrix[1, 2]) * z / camera_matrix[1, 1]
    return np.stack((x, y, z), axis=-1).astype(np.float32)


def _project_nearest(points, camera_matrix, shape):
    """Projects points into an image, keeping the nearest point where several land on one pixel."""
    points = points[points[:, 2] > 0]
    columns = np.round(points[:, 0] * camera_matrix[0, 0] / points[:, 2] + camera_matrix[0, 2]).astype(np.intp)
    rows = np.round(points[:, 1] * camera_matrix[1, 1] / points[:, 2] + camera_matrix[1, 2]).astype(np.intp)
    inside = (rows >= 0) & (rows < shape[0]) & (columns >= 0) & (columns < shape[1])
    rows, columns, points = rows[inside], columns[inside], points[inside]

    order = np.argsort(points[:, 2])
    _, first = np.unique(rows[order] * shape[1] + columns[order], return_index=True)
    nearest = order[first]
    rows, columns, points = rows[nearest], columns[nearest], points[nearest]
    depth_image = np.zeros(shape, dtype=np.float32)
    depth_image[rows, columns] = points[:, 2]
    return rows, columns, points, depth_image
