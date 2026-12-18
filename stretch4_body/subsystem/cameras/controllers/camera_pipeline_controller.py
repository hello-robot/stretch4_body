import logging

logger = logging.getLogger(__name__)
from stretch4_body.subsystem.cameras.enums.distortion_models import DistortionModels
from stretch4_body.subsystem.cameras.adapters.synced_camera import SyncedCamera
from stretch4_body.subsystem.cameras.adapters.camera_adapter import CameraAdapter
from enum import Enum
import queue
import threading
import time
from collections.abc import Callable, Generator
import numpy as np
from stretch4_body.subsystem.cameras.detectors.detector_ai_models import AIModelWrapper, do_object_detection
from stretch4_body.subsystem.cameras.detectors.detector_aruco import do_aruco_detection
import cv2
import rerun as rr

from stretch4_body.subsystem.cameras.enums.aruco_dictionary import ArucoDictionary
from stretch4_body.subsystem.cameras.models.camera_calibration import (
    RGBCameraCalibration,
)
from stretch4_body.subsystem.cameras.cv_utils import (
    RectifyMaps,
    get_recify_maps,
    rectify,
)
from stretch4_body.subsystem.cameras.enums.recording_file_format import RecordingFileFormat
from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
from stretch4_body.subsystem.cameras.models.image_write_to_disk import DEFAULT_RECORDING_CHUNK_SECONDS, RgbImageToWriteToDisk, add_image_to_save_queue, create_directory_if_it_does_not_exist, saver_thread
from stretch4_body.subsystem.cameras.models.image_frame import ImageFrame, SyncedImageFrame
from stretch4_body.subsystem.cameras.models.imu_sample import ImuSample
from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig
from stretch4_body.subsystem.cameras.rerun_utils import RerunAsyncLogger




class RecordRgbShowImageIn(Enum):
    """Decide the program to show images in: Rerun or OpenCV Imshow"""
    RERUN = 0
    CVIMSHOW = 1


class RGBPipelineController:
    """Initialized with the info required to setup a pipeline to capture and post-process an image captured from a camera device
    to do image saving, cropping, rotating, object detection, aruco detection, and more."""

    def __init__(
        self,
        camera_type: "RGBCameras",
        recording_directory: str | None,
        show_image_in: "RecordRgbShowImageIn | None",
        is_rotate: bool,
        is_rectify: bool,
        is_crop: bool,
        ai_models_to_use: list[AIModelWrapper],
        detect_aruco_marker_size: float|None,
        is_open_camera: bool = True,
        enable_pointcloud: bool = False,
        recording_file_format: RecordingFileFormat = RecordingFileFormat.png,
        recording_chunk_seconds: float | None = DEFAULT_RECORDING_CHUNK_SECONDS,
        camera_configs: "dict[RGBCameras, RGBCameraConfig] | None" = None,
        on_imu: "Callable[[ImuSample], None] | None" = None,
        is_use_sensor_client: bool = False,
    ):
        """
        `detect_aruco_marker_size`: Runs ArUco detection if a float >= 0.0 is provided. If length is 0.0, the ArUco markers will be detected, but distance will not be printed. If length > 0.0 and calibration is available, ArUco pose and L2 distance to the marker will be displayed.

        `recording_file_format`: The format frames are written to disk in, when `recording_directory` is provided.

        `recording_chunk_seconds`: How long each file of a video recording is, so that an interrupted
        recording stays playable up to the last completed chunk. 0 or None writes a single file.

        `camera_configs`: Opens some of the cameras with a configuration of your own instead of the
        one in `CAMERA_CONFIGS`, keyed by the camera it applies to.

        `on_imu`: Called from a driver thread with every reading of the gripper camera's IMU (100 Hz).
        Only for `RGBCameras.gripper_rgbd`.

        `is_use_sensor_client`: Gets frames from the Stretch Body Server, which must be running, instead of
        opening the camera. The camera's settings, such as its exposure, cannot be changed then.
        """
        self.recording_directory = recording_directory
        self.recording_file_format = recording_file_format
        self.recording_chunk_seconds = recording_chunk_seconds
        self.camera_type = camera_type
        self.camera_configs = {
            configured_type.base: config for configured_type, config in (camera_configs or {}).items()
        }
        self.show_image_in = show_image_in
        self.is_rectify = is_rectify
        self.is_crop = is_crop
        self.ai_models_to_use = ai_models_to_use
        self.detect_aruco_marker_size = detect_aruco_marker_size
        self.detect_aruco_dictionaries_to_detect = ArucoDictionary.all_1000()
        self.is_rotate = is_rotate
        self.enable_pointcloud = enable_pointcloud
        self.on_imu = on_imu
        self.is_use_sensor_client = is_use_sensor_client

        self.ai_models: list[AIModelWrapper] = []
        self.rectify_maps: "RectifyMaps | None" = None
        self._camera: CameraAdapter|SyncedCamera|None= None

        self.frame_number = 0

        self.camera_calibration:RGBCameraCalibration|None = None
        try:
            self.camera_calibration = RGBCameraCalibration.load_calibration_from_fleet_path(
                camera_type=self.camera_type, is_flip_width_and_height=False
            )
        except Exception as e: ...

        self.save_rgb_queue: queue.Queue[RgbImageToWriteToDisk] = queue.Queue(maxsize=500)

        self.stop_event = threading.Event()

        # Set when the user quits again rather than waiting for the queued frames to be written.
        self.abandon_save_event = threading.Event()

        # Set by the saver thread once every recording file has been closed.
        self.save_finished_event = threading.Event()

        # Synced camera types have no configuration of their own, but their save threads are never
        # started either - the per-camera copies made in get_frame_synced() do the writing.
        video_fps = 30.0 if self.camera_type.is_synced_camera_type() else float(self.camera_config.fps)

        self.save_thread = threading.Thread(
            target=saver_thread,
            args=(
                self.stop_event,
                self.save_rgb_queue,
                self.recording_file_format,
                video_fps,
                self.abandon_save_event,
                self.save_finished_event,
                self.recording_chunk_seconds,
            ),
            daemon=True,
        )

        self.rerun_logger: RerunAsyncLogger | None = None

        # get_frame_synced() records through one controller per camera. They are kept here so that
        # stopping this controller also stops them and waits for their recordings to be written out.
        self.child_pipeline_controllers: list["RGBPipelineController"] = []

        self.save_directory = None
        if self.recording_directory:
             if not self.camera_type.is_synced_camera_type():
                # We don't need to create folders for is_synced_camera_type, 
                # they get their own instances of left/right/center in the pipeline, 
                # and their folders get created on init.
                self.save_directory, time_string = create_directory_if_it_does_not_exist(
                    self.recording_directory, self.camera_type
                )

        if is_open_camera:
            self.open_camera()

    @property
    def camera_config(self) -> RGBCameraConfig:
        """The configuration this controller's camera is opened with, override included.

        Synced camera types have no configuration of their own; ask the cameras they are composed of.
        """
        return self.camera_type.config_or(self.camera_configs.get(self.camera_type.base))

    def open_camera(self):
        if self.is_use_sensor_client:
            from stretch4_body.subsystem.cameras.adapters.sensor_client_camera_adapter import (
                SensorClientCameraAdapter,
                SensorClientSyncedCamera,
            )
            if self.camera_type.is_synced_camera_type():
                self._camera = SensorClientSyncedCamera(self.camera_type, on_imu=self.on_imu, configs=self.camera_configs)
            else:
                self._camera = SensorClientCameraAdapter(self.camera_config, stop_event=self.stop_event)
        elif self.camera_type.is_synced_camera_type():
            self._camera = self.camera_type.start_synced(stop_event=self.stop_event,enable_pointcloud=self.enable_pointcloud, configs=self.camera_configs, on_imu=self.on_imu)
        else:
            self._camera = self.camera_type.start(stop_event=self.stop_event, config=self.camera_configs.get(self.camera_type.base))

    @property
    def camera(self):
        if self._camera is None:
            raise Exception("Camera is not initialized. Did you call start()?")
        return self._camera

    def _show_rererun(self, color_image: np.ndarray):
        if self.rerun_logger is None:
             self.rerun_logger = RerunAsyncLogger(camera_name=self.camera_type.name)
        
        self.rerun_logger.log_image(f"Cameras/{self.camera_type.name}/image", color_image)

    def _show_cvimshow(self, color_image: np.ndarray):
        cv2.namedWindow(self.camera_type.name, cv2.WINDOW_NORMAL)
        cv2.imshow(self.camera_type.name, color_image)
        if cv2.getWindowProperty(self.camera_type.name, cv2.WND_PROP_VISIBLE) < 1:
            self.stop_event.set()

        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.stop_event.set()


    def show_image(self, color_image: np.ndarray):
        if self.show_image_in is RecordRgbShowImageIn.RERUN:
            self._show_rererun(color_image)
        elif self.show_image_in is RecordRgbShowImageIn.CVIMSHOW:
            self._show_cvimshow(color_image)

    def _run_object_detection(self, color_image: np.ndarray, frame: ImageFrame):        
        output_image, results = do_object_detection(
            color_image=color_image,
            ai_models=self.ai_models_to_use,
            is_visualize=self.show_image_in is not None
        )
        frame.ai_model_results = results
        return output_image

    def _run_aruco_detection(self, color_image: np.ndarray):
        color_image = do_aruco_detection(color_image, camera_calibration=self.camera_calibration, marker_length=self.detect_aruco_marker_size, dictionaries_to_detect=self.detect_aruco_dictionaries_to_detect)

        return color_image

    def _run_rectify(self, color_image: np.ndarray):        
        if self.camera_calibration is None:
            raise Exception("Camera calibration is None.")
        
        if self.camera_calibration.distortion_model.is_fisheye() and not self.camera_calibration.distortion_model is DistortionModels.omnidir:
            if self.rectify_maps is None:
                # Compute rectify maps once
                balance = 0.0
                fov_scale = 0.8
                self.rectify_maps = get_recify_maps(
                    color_image,
                    sim_cam_matrix=self.camera_calibration.camera_matrix,
                    sim_cam_distortion_coeffs=self.camera_calibration.distortion_coefficients,
                    balance=balance,
                    fov_scale=fov_scale,
                )

        return rectify(color_image, self.camera_calibration.camera_matrix, self.camera_calibration.distortion_coefficients,self.camera_calibration.distortion_model, rectify_maps=self.rectify_maps)

    def _run_crop(self, color_image: np.ndarray):
        h, w = color_image.shape[:2]
        width_crop_percentage_left = 0.2
        width_crop_percentage_right = 0.1
        if self.camera_type.is_right():
            width_crop_percentage_left = 0.15
            width_crop_percentage_right = 0.15
        height_crop_percentage_up = 0.20
        height_crop_percentage_down = 0.1
        crop_x = int(w * width_crop_percentage_left)
        crop_y = int(h * height_crop_percentage_up)
        crop_x_end = w - int(w * width_crop_percentage_right)
        crop_y_end = h - int(h * height_crop_percentage_down)
        color_image = color_image[crop_y:crop_y_end, crop_x:crop_x_end]

        return color_image

    def save_frame(self, color_image:np.ndarray, rgb_timestamp:float,):
        if self.save_directory is None: return

        add_image_to_save_queue(
            directory=self.save_directory,
            camera_type=self.camera_type,
            color_image=color_image,
            rgb_timestamp=rgb_timestamp,
            frame_number=self.frame_number,
            save_rgb_queue=self.save_rgb_queue,
            file_format=self.recording_file_format,
        )

    def run_pipeline(self, frame: ImageFrame):
        """Runs the image pipeline that handles uncompressing, cropping, rectifying, calibration, object detection, ArUco detection, etc.."""

        color_image = frame.uncompress() if frame.is_compressed() else frame.image

        frame.image_raw = color_image.copy()
        
        if self.is_rectify:
            color_image = self._run_rectify(
                color_image=color_image,
            )
        
        if self.is_rotate and self.camera_type.config.rotate_number_of_times:
            color_image = np.rot90(color_image, k=self.camera_type.config.rotate_number_of_times)

        # Note: Running crop after rotation would mean crop params are relative to the rotated image.
        if self.is_crop:
            color_image = self._run_crop(color_image=color_image)

        if self.detect_aruco_marker_size is not None:
            color_image = self._run_aruco_detection(color_image)

        if self.ai_models_to_use:
            color_image = self._run_object_detection(color_image, frame)

        self.save_frame(color_image=color_image, rgb_timestamp=frame.timestamp)

        frame.image = color_image
    
    def _start_rerun(self):
        rr.init(self.camera_type.name, spawn=False)
        rr.spawn(memory_limit="4GB")
        
        import rerun.blueprint as rrb
        from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras

        if self.camera_type.base == RGBCameras.gripper_rgbd:
             blueprint = rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Spatial2DView(name="Gripper Depth", origin="Cameras/gripper_rgbd/depth"),
                    rrb.Spatial2DView(name="Gripper Right", origin="Cameras/gripper_right/image"),
                ),
                collapse_panels=True
            )
        elif self.camera_type.base == RGBCameras.head_left_right:
            blueprint = rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Spatial2DView(name="Head Left", origin="Cameras/head_left/image"),
                    rrb.Spatial2DView(name="Head Right", origin="Cameras/head_right/image"),
                ),
                collapse_panels=True
            )
        elif self.camera_type.base == RGBCameras.head_left_right_center:
            blueprint = rrb.Blueprint(
                rrb.Horizontal(
                    rrb.Spatial2DView(name="Head Left", origin="Cameras/head_left/image"),
                    rrb.Spatial2DView(name="Head Center", origin="Cameras/head_center/image"),
                    rrb.Spatial2DView(name="Head Right", origin="Cameras/head_right/image"),
                ),
                collapse_panels=True
            )
        else:
            blueprint = rrb.Blueprint(
                rrb.Spatial2DView(name=self.camera_type.name.upper(), origin=f"Cameras/{self.camera_type.name}/image"),
                collapse_panels=True
            )
        rr.send_blueprint(blueprint)
        # rr.init(camera_type.name, spawn=True)
    
    def get_frame_synced(self, is_run_pipeline: bool) -> Generator[SyncedImageFrame, None, None]:
        """
        Starts the capture loop for synced imagery. This means that left/right cameras are being captured and synced. Sometimes the center camera is being recorded as well.
        Yields the captured frames.
        """
        if self._camera is None:
            raise RuntimeError("Camera is not opened. Did you call rgb_pipeline_controller.camera_open?")

        if not self._camera.is_open():
            raise RuntimeError("Camera is not open. Did you call rgb_pipeline_controller.camera_open()?")

        if self.stop_event.is_set():
            raise RuntimeError("The stop event is set, the pipeline should have stopped.")
        
        if not self.camera_type.is_synced_camera_type():
            raise Exception("get_frame_synced() can only be called for a synced camera type. Use get_frame() instead.")
        
        if not isinstance(self._camera, SyncedCamera):
            raise RuntimeError(f"The opened camera is of the wrong type. Expected a SyncedCamera instance, but got {type(self._camera)}")
        
        if self.show_image_in is RecordRgbShowImageIn.RERUN:
            self._start_rerun()

        left = RGBCameras.left()
        right = RGBCameras.right()
        center = RGBCameras.center()

        if self.camera_type.base == RGBCameras.gripper_rgbd:
            left = RGBCameras.gripper_left
            right = RGBCameras.gripper_right

        left_pipeline_controller = self.copy_for(left, is_open_camera=False)
        right_pipeline_controller = self.copy_for(right, is_open_camera=False)
        use_center = self.camera_type.base == RGBCameras.head_left_right_center
        center_pipeline_controller = None
        if use_center:
            center_pipeline_controller = self.copy_for(center, is_open_camera=False)
            center_pipeline_controller.is_crop = False # Hack / baked in logic - we don't normally want to crop center image.

        self.child_pipeline_controllers = [
            pipeline_controller
            for pipeline_controller in (left_pipeline_controller, right_pipeline_controller, center_pipeline_controller)
            if pipeline_controller is not None
        ]

        if self.recording_directory is not None:
            left_pipeline_controller.save_thread.start()
            right_pipeline_controller.save_thread.start()
            if center_pipeline_controller is not None:
                center_pipeline_controller.save_thread.start()

        for frame in self._camera.get_frames():

            if self.stop_event.is_set():
                break

            if is_run_pipeline and frame is not None:
                left_pipeline_controller.run_pipeline(frame.left)
                right_pipeline_controller.run_pipeline(frame.right)
                if frame.center is not None and center_pipeline_controller is not None:
                    center_pipeline_controller.run_pipeline(frame.center)

            left_pipeline_controller.show_image(frame.left.image)
            right_pipeline_controller.show_image(frame.right.image)

            if frame.center is not None and center_pipeline_controller is not None:
                center_pipeline_controller.show_image(frame.center.image)

            if frame.depth is not None and self.show_image_in is RecordRgbShowImageIn.RERUN:
                if self.rerun_logger is None:
                    self.rerun_logger = RerunAsyncLogger(camera_name=self.camera_type.name)
                self.rerun_logger.log_any(
                    f"Cameras/{self.camera_type.name}/depth",
                    rr.DepthImage(frame.depth),
                )

            if frame.pointcloud is not None and self.show_image_in is RecordRgbShowImageIn.RERUN:
                if self.rerun_logger is None:
                    self.rerun_logger = RerunAsyncLogger(camera_name=self.camera_type.name)
                self.rerun_logger.log_any(
                    f"Pointclouds/{self.camera_type.name}",
                    rr.Points3D(frame.pointcloud, colors=frame.pointcloud_colors, radii=[0.0025]),
                )

            yield frame

            self.frame_number += 1


    def get_frame(self, is_run_pipeline: bool) -> Generator[ImageFrame, None, None]:
        """
        if `is_run_pipeline` is true, the captured image will be fed into the pipeline. Otherwise, the raw image is returned.
        Yields the captured frames.
        """
        if self._camera is None:
            raise RuntimeError("Camera is not opened. Did you call rgb_pipeline_controller.camera_open?")

        if self.camera_type.is_synced_camera_type():
            raise RuntimeError(f"{self.camera_type} is a synced camera, use get_frame_synced() instead.")
        
        if self.stop_event.is_set():
            raise RuntimeError("The stop event is set, the pipeline should have stopped.")
        
        if not isinstance(self._camera, CameraAdapter):
            raise RuntimeError(f"The opened camera is of the wrong type. Expected a CameraAdapter instance, but got {type(self._camera)}")
        
        if self.show_image_in is RecordRgbShowImageIn.RERUN:
            self._start_rerun()

        if self.recording_directory is not None:
            self.save_thread.start()

        for frame in self._camera.get_frames():

            if self.stop_event.is_set():
                break

            if is_run_pipeline and frame is not None:
                self.run_pipeline(frame)

            self.show_image(frame.image)

            yield frame

            self.frame_number += 1
            
    def copy_for(self, camera_type: RGBCameras, is_open_camera: bool):
        """Create a copy with this camera type"""
        copy = RGBPipelineController(
            camera_type=camera_type,
            recording_directory=self.recording_directory,
            show_image_in=self.show_image_in,
            is_rotate=self.is_rotate,
            is_rectify=self.is_rectify,
            is_crop=self.is_crop,
            ai_models_to_use=self.ai_models_to_use,
            detect_aruco_marker_size=self.detect_aruco_marker_size,
            is_open_camera=is_open_camera,
            enable_pointcloud=self.enable_pointcloud,
            recording_file_format=self.recording_file_format,
            recording_chunk_seconds=self.recording_chunk_seconds,
            camera_configs=self.camera_configs,
        )
        return copy


    def focus_roi(self, roi: list[int] ):
        self.camera.focus_roi(roi)

    def set_calibration_exposure_preset(self):
        """
        These exposure settings work best for 450-650 lux ambient lighting.
        This was tested by using the max brightness and the white light setting on the 
        2800-6500K Dimmable Photography Light Panels set 2ft horizontally from the mast on either side of the robot.
        The height of the bottom of each light panel is 5ft from the floor.
        The panels are angled 45 degrees toward the charuco board vertically, about 10 degrees toward the floor.
        """
        self.set_manual_exposure_left_right(int(4000), 100)
        self.set_manual_exposure_center(int(10000), 200)

    
    def set_manual_exposure(self, exposure_time: int, iso: int):
        """
        exposure_time: Exposure time
        iso: Sensitivity as ISO value, usual range 100..1600
        """
        self.camera.set_manual_exposure(exposure_time, iso)

    def set_manual_exposure_left_right(self, exposure_time: int, iso: int):
        """
        exposure_time: Exposure time
        iso: Sensitivity as ISO value, usual range 100..1600
        """
        self.camera.set_manual_exposure(exposure_time, iso, RGBCameras.left())
        self.camera.set_manual_exposure(exposure_time, iso, RGBCameras.right())

    def set_manual_exposure_center(self, exposure_time: int, iso: int):
        """
        exposure_time: Exposure time
        iso: Sensitivity as ISO value, usual range 100..1600
        """
        self.camera.set_manual_exposure(exposure_time, iso, RGBCameras.center())
    
    def set_auto_exposure(self, limit_max: int | None = None):
        self.camera.set_auto_exposure(limit_max)
    
    def set_manual_white_balance(self, color_temperature: int):
        """
        Set manual white balance.
        
        Args:
            color_temperature: Light source color temperature in kelvins, between 1000 and 12000.
            camera_type: The camera to apply this to.
        """
        self.camera.set_manual_white_balance(color_temperature)
    
    def set_auto_white_balance(self):
        self.camera.set_auto_white_balance()

    def set_brightness(self, value: int):
        """
        Set image brightness.
        
        Args:
            value: Brightness, range -10..10, default 0
        """
        self.camera.set_brightness(value)

    def set_contrast(self, value: int):
        """
        Set image contrast.
        
        Args:
            value: Contrast, range -10..10, default 0
        """
        self.camera.set_contrast(value)

    def set_saturation(self, value: int):
        """
        Set image saturation.
        
        Args:
            value: Saturation, range -10..10, default 0
        """
        self.camera.set_saturation(value)

    def set_sharpness(self, value: int):
        """
        Set image sharpness.
        
        Args:
            value: Sharpness, range 0..4, default 1
        """
        self.camera.set_sharpness(value)

    def wait_for_recording_to_be_written(self, poll_period_s: float = 0.1, abandon_timeout_s: float = 10.0):
        """Blocks until every captured frame has been written to disk.

        Quitting while frames are still queued kills the saver thread mid-write, which leaves a video
        file without its index, and therefore unplayable.

        Interrupting the wait drops whatever is still queued, but still gives the saver thread a
        moment to close its files so that what was captured before the interrupt stays playable.

        The wait polls instead of joining the thread, because a `Thread.join()` that is interrupted by
        a KeyboardInterrupt leaves the thread's state unreliable to query afterwards.
        """
        if not self.save_thread.is_alive():
            return

        frames_left = self.save_rgb_queue.qsize()
        if frames_left:
            logger.info(f"{self.camera_type.name}: finishing writing {frames_left} frames to disk, please wait...")

        time_of_last_log = time.monotonic()

        while not self.save_finished_event.is_set():
            try:
                time.sleep(poll_period_s)
            except KeyboardInterrupt:
                logger.warning(
                    f"{self.camera_type.name}: interrupted, dropping {self.save_rgb_queue.qsize()} frames that were not written yet."
                )
                self.abandon_save_event.set()
                self._wait_for_save_to_be_abandoned(poll_period_s, abandon_timeout_s)
                return

            if time.monotonic() - time_of_last_log >= 1.0:
                time_of_last_log = time.monotonic()
                frames_left = self.save_rgb_queue.qsize()
                if frames_left:
                    logger.info(f"{self.camera_type.name}: {frames_left} frames left to write...")

    def _wait_for_save_to_be_abandoned(self, poll_period_s: float, timeout_s: float):
        """Waits for the saver thread to close its files after it was told to drop the queued frames."""
        deadline = time.monotonic() + timeout_s

        while not self.save_finished_event.is_set() and time.monotonic() < deadline:
            try:
                time.sleep(poll_period_s)
            except KeyboardInterrupt:
                logger.warning(f"{self.camera_type.name}: the recording may be incomplete or unplayable.")
                return

    def stop(self):
        self.stop_event.set()
        if self._camera is not None:
            self._camera.stop()
        for child_pipeline_controller in self.child_pipeline_controllers:
            child_pipeline_controller.stop()
        self.wait_for_recording_to_be_written()
        if self.rerun_logger is not None:
            self.rerun_logger.stop()

class RGBPipelineControllerROS(RGBPipelineController):
    """
    A specialized controller that leverages stretch_python_bridge's StreamManager for camera streams.
    This adapter allows using camera tools with ROS2 camera nodes.
    """
    def __init__(self, camera_type: "RGBCameras", recording_directory: str | None, show_image_in: "RecordRgbShowImageIn | None", is_rotate: bool, is_rectify: bool, is_crop: bool, ai_models_to_use: list[AIModelWrapper], detect_aruco_marker_size: float|None, is_open_camera: bool = True, enable_pointcloud: bool = False, recording_file_format: RecordingFileFormat = RecordingFileFormat.png, recording_chunk_seconds: float | None = DEFAULT_RECORDING_CHUNK_SECONDS, camera_configs: "dict[RGBCameras, RGBCameraConfig] | None" = None):
        super().__init__(
            camera_type=camera_type,
            recording_directory=recording_directory,
            show_image_in=show_image_in,
            is_rotate=is_rotate,
            is_rectify=is_rectify,
            is_crop=is_crop,
            ai_models_to_use=ai_models_to_use,
            detect_aruco_marker_size=detect_aruco_marker_size,
            is_open_camera=False,
            enable_pointcloud=enable_pointcloud,
            recording_file_format=recording_file_format,
            recording_chunk_seconds=recording_chunk_seconds,
            camera_configs=camera_configs,
        )
        
        try:
            from stretch_python_bridge.stream_manager import StreamManager
        except ImportError:
            raise ImportError("stretch_python_bridge not found. Did you colcon build? Please source ROS 2 workspace.")

        # Only the controller that actually reads topics needs a StreamManager. The per-camera copies
        # made by get_frame_synced() just post-process frames, and spinning up a ROS node plus an
        # executor thread for each of them would compete with this one for the GIL.
        self.stream_manager = StreamManager() if is_open_camera else None

        self.generator = None

    def copy_for(self, camera_type: "RGBCameras", is_open_camera: bool):
        copy = RGBPipelineControllerROS(
            camera_type=camera_type,
            recording_directory=self.recording_directory,
            show_image_in=self.show_image_in,
            is_rotate=self.is_rotate,
            is_rectify=self.is_rectify,
            is_crop=self.is_crop,
            ai_models_to_use=self.ai_models_to_use,
            detect_aruco_marker_size=self.detect_aruco_marker_size,
            is_open_camera=is_open_camera,
            enable_pointcloud=self.enable_pointcloud,
            recording_file_format=self.recording_file_format,
            recording_chunk_seconds=self.recording_chunk_seconds,
            camera_configs=self.camera_configs,
        )
        return copy

    def _to_image_frame(self, ros_frame) -> ImageFrame:
        """Wraps a frame from the bridge, preserving the sensor's sequence number when the publisher sent one.

        ROS 2 has no `header.seq`, so the camera node appends the device sequence number to
        `CompressedImage.format`. When it is missing (the raw `Image` topics have nowhere to carry it)
        we fall back to this controller's own frame counter, which cannot detect dropped frames.
        """
        frame_number = ros_frame.frame_number if getattr(ros_frame, "frame_number", None) is not None else self.frame_number

        return ImageFrame(
            timestamp=ros_frame.timestamp,
            frame_number=frame_number,
            image=ros_frame.image,
            compression_format=getattr(ros_frame, "compression_format", ""),
        )

    def _camera_stream(self, camera_type: "RGBCameras"):
        """The bridge generator for `camera_type`, subscribing to its compressed topic when it is a compressed variant."""
        if self.stream_manager is None:
            raise RuntimeError("This controller was created with is_open_camera=False and cannot read camera topics.")

        try:
            from stretch_python_bridge import stream_camera_left, stream_camera_right, stream_camera_center
            from stretch_python_bridge import stream_camera_left_compressed, stream_camera_right_compressed, stream_camera_center_compressed
            from stretch_python_bridge import stream_gripper_left, stream_gripper_right, stream_gripper_stereo
            from stretch_python_bridge import stream_gripper_left_compressed, stream_gripper_right_compressed
        except ImportError:
            raise ImportError("stretch_python_bridge not found. Did you colcon build? Please source ROS 2 workspace.")

        is_compressed = camera_type.is_compressed_variant
        is_gripper = camera_type.base in (RGBCameras.gripper_left, RGBCameras.gripper_right)

        if is_gripper:
            if camera_type.base == RGBCameras.gripper_left:
                stream = stream_gripper_left_compressed if is_compressed else stream_gripper_left
            else:
                stream = stream_gripper_right_compressed if is_compressed else stream_gripper_right
        elif camera_type.is_left():
            stream = stream_camera_left_compressed if is_compressed else stream_camera_left
        elif camera_type.is_right():
            stream = stream_camera_right_compressed if is_compressed else stream_camera_right
        elif camera_type.is_center():
            stream = stream_camera_center_compressed if is_compressed else stream_camera_center
        else:
            raise NotImplementedError(f"Camera {camera_type} is not supported.")

        return stream(stream_manager=self.stream_manager)

    def get_frame(self, is_run_pipeline: bool) -> Generator[ImageFrame, None, None]:
        if self.camera_type.is_synced_camera_type():
            raise RuntimeError(f"{self.camera_type} is a synced camera, use get_frame_synced() instead.")

        if self.show_image_in is RecordRgbShowImageIn.RERUN:
            self._start_rerun()

        if self.recording_directory is not None:
            self.save_thread.start()

        camera_generator = self._camera_stream(self.camera_type)

        self.generator = self.stream_manager.stream()

        try:
            for _ in self.generator:
                if self.stop_event.is_set():
                    break

                ros_frame = self.stream_manager.get(camera_generator)
                if ros_frame is None:
                    logger.info("ros_frame is None in get_frame")
                    continue

                frame = self._to_image_frame(ros_frame)

                if is_run_pipeline:
                    self.run_pipeline(frame)

                self.show_image(frame.image)
                yield frame

                self.frame_number += 1
        finally:
            self.stop()

    def get_frame_synced(self, is_run_pipeline: bool) -> Generator[SyncedImageFrame, None, None]:
        if not self.camera_type.is_synced_camera_type():
            raise Exception("get_frame_synced() can only be called for a synced camera type. Use get_frame() instead.")
        
        try:
            from stretch_python_bridge import (
                decode_compressed_depth,
                is_compressed_depth,
                stream_gripper_stereo,
                stream_gripper_stereo_compressed,
                stream_gripper_stereo_points,
            )
        except ImportError:
            raise ImportError("stretch_python_bridge not found. Did you colcon build? Please source ROS 2 workspace.")

        import rerun as rr

        if self.show_image_in is RecordRgbShowImageIn.RERUN:
            self._start_rerun()

        is_gripper = self.camera_type.base == RGBCameras.gripper_rgbd
        if is_gripper:
            left = self.camera_type.matching_variant_of(RGBCameras.gripper_left)
            right = self.camera_type.matching_variant_of(RGBCameras.gripper_right)
        else:
            left = self.camera_type.matching_variant_of(RGBCameras.left())
            right = self.camera_type.matching_variant_of(RGBCameras.right())

        left_pipeline_controller = self.copy_for(left, is_open_camera=False)
        right_pipeline_controller = self.copy_for(right, is_open_camera=False)

        use_center = self.camera_type.base == RGBCameras.head_left_right_center
        center_pipeline_controller = None
        center = None
        if use_center:
            center = self.camera_type.matching_variant_of(RGBCameras.center())
            center_pipeline_controller = self.copy_for(center, is_open_camera=False)
            center_pipeline_controller.is_crop = False

        self.child_pipeline_controllers = [
            pipeline_controller
            for pipeline_controller in (left_pipeline_controller, right_pipeline_controller, center_pipeline_controller)
            if pipeline_controller is not None
        ]

        if self.recording_directory is not None:
            left_pipeline_controller.save_thread.start()
            right_pipeline_controller.save_thread.start()
            if center_pipeline_controller is not None:
                center_pipeline_controller.save_thread.start()

        center_generator = None
        depth_generator = None
        pointcloud_generator = None

        left_generator = self._camera_stream(left)
        right_generator = self._camera_stream(right)

        if is_gripper:
            # The depth map is 16-bit, so the compressed variant gets a PNG on the compressedDepth
            # topic rather than the MJPEG the color cameras get. Either way SyncedImageFrame.depth
            # ends up a decoded 16-bit map, so callers never see which topic it came from.
            depth_generator = (
                stream_gripper_stereo_compressed(stream_manager=self.stream_manager)
                if self.camera_type.is_compressed_variant
                else stream_gripper_stereo(stream_manager=self.stream_manager)
            )
            if self.enable_pointcloud:
                pointcloud_generator = stream_gripper_stereo_points(stream_manager=self.stream_manager)
        elif use_center and center is not None:
            center_generator = self._camera_stream(center)

        self.generator = self.stream_manager.stream()

        try:
            for _ in self.generator:
                if self.stop_event.is_set():
                    break

                left_ros_frame = self.stream_manager.get(left_generator)
                right_ros_frame = self.stream_manager.get(right_generator)
                center_ros_frame = self.stream_manager.get(center_generator) if center_generator is not None else None
                depth_ros_frame = self.stream_manager.get(depth_generator) if depth_generator is not None else None
                pointcloud_ros_frame = self.stream_manager.get(pointcloud_generator) if pointcloud_generator is not None else None

                if left_ros_frame is None or right_ros_frame is None:
                    continue
                if is_gripper and depth_ros_frame is None:
                    continue

                depth_image = None
                if depth_ros_frame is not None:
                    depth_image = (
                        decode_compressed_depth(depth_ros_frame.image)
                        if is_compressed_depth(depth_ros_frame.compression_format)
                        else depth_ros_frame.image
                    )

                frame = SyncedImageFrame(
                    timestamp=left_ros_frame.timestamp,
                    left=self._to_image_frame(left_ros_frame),
                    right=self._to_image_frame(right_ros_frame),
                    depth=depth_image,
                    pointcloud=pointcloud_ros_frame.points if pointcloud_ros_frame is not None else None,
                    pointcloud_color=pointcloud_ros_frame.colors if pointcloud_ros_frame is not None else None,
                )

                # The center camera runs at its own (much lower) frame rate, so a synced frame without a
                # fresh center image is still a good left/right frame. Leave center as None rather than
                # throttling left/right down to the center camera's rate.
                if use_center and center_ros_frame is not None:
                    frame.center = self._to_image_frame(center_ros_frame)

                if is_run_pipeline:
                    left_pipeline_controller.run_pipeline(frame.left)
                    right_pipeline_controller.run_pipeline(frame.right)
                    if frame.center is not None and center_pipeline_controller is not None:
                        center_pipeline_controller.run_pipeline(frame.center)

                left_pipeline_controller.show_image(frame.left.image)
                right_pipeline_controller.show_image(frame.right.image)

                if frame.center is not None and center_pipeline_controller is not None:
                    center_pipeline_controller.show_image(frame.center.image)

                if frame.depth is not None and self.show_image_in is RecordRgbShowImageIn.RERUN:
                    if self.rerun_logger is None:
                        self.rerun_logger = RerunAsyncLogger(camera_name=self.camera_type.name)
                    self.rerun_logger.log_any(
                        f"Cameras/{self.camera_type.name}/depth",
                        rr.DepthImage(frame.depth),
                    )

                if frame.pointcloud is not None and self.show_image_in is RecordRgbShowImageIn.RERUN:
                    if self.rerun_logger is None:
                        self.rerun_logger = RerunAsyncLogger(camera_name=self.camera_type.name)
                    self.rerun_logger.log_any(
                        f"Pointclouds/{self.camera_type.name}",
                        rr.Points3D(frame.pointcloud, colors=frame.pointcloud_color, radii=[0.0025]),
                    )

                yield frame

                self.frame_number += 1
                left_pipeline_controller.frame_number += 1
                right_pipeline_controller.frame_number += 1
                if center_pipeline_controller is not None:
                    center_pipeline_controller.frame_number += 1

        finally:
            # stop() stops the per-camera controllers and waits for their recordings to be written.
            self.stop()

    def stop(self):
        super().stop()
        if self.stream_manager is not None:
            self.stream_manager.close()
        if self.generator is not None:
            try:
                self.generator.close()
            except Exception:
                pass

    def open_camera(self): pass
    def focus_roi(self, roi: list[int] ): raise NotImplementedError
    def set_manual_exposure(self, exposure_time: int, iso: int): raise NotImplementedError
    def set_manual_exposure_left_right(self, exposure_time: int, iso: int): raise NotImplementedError
    def set_manual_exposure_center(self, exposure_time: int, iso: int): raise NotImplementedError
    def set_auto_exposure(self, limit_max: int | None = None): raise NotImplementedError
    def set_manual_white_balance(self, color_temperature: int): raise NotImplementedError
    def set_auto_white_balance(self): raise NotImplementedError
    def set_brightness(self, value: int): raise NotImplementedError
    def set_contrast(self, value: int): raise NotImplementedError
    def set_saturation(self, value: int): raise NotImplementedError
    def set_sharpness(self, value: int): raise NotImplementedError
