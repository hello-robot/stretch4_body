"""
Adapter for connecting and controlling the Luxonis Short-Range stereo camera pair used in Stretch's wrist.
"""

import logging
import threading

logger = logging.getLogger(__name__)
import depthai as dai

from stretch4_body.subsystem.cameras.cv_utils import RectifyMaps
from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig
from stretch4_body.subsystem.cameras.adapters.luxonis_camera_adapter import LuxonisCameraAdapter, clear_device_cache
from stretch4_body.subsystem.cameras.adapters.synced_camera import SyncedCamera
from stretch4_body.subsystem.cameras.models.image_frame import SyncedImageFrame, ImageFrame
from stretch4_body.subsystem.cameras.models.imu_sample import ImuSample
from collections.abc import Callable
import dataclasses
import numpy as np
import datetime


IMU_RATE_HZ = 100
FUSING_IMU = "BNO08"
"""IMUs whose name starts with this compute orientation and remove gravity on-chip, e.g. the BNO086."""


class GripperCameraLuxonis(SyncedCamera):
    """Start a stream with the gripper left/right stereo cameras and the point cloud pipeline."""
    def __init__(self, left: RGBCameraConfig, right: RGBCameraConfig, enable_pointcloud: bool = False,
                 on_imu: Callable[[ImuSample], None] | None = None):
        """`on_imu` is called from a driver thread with every IMU reading (100 Hz), as soon as it arrives.
        `has_imu` says whether this camera has one that can be read."""
        self.do_sync_frames = True
        self.enable_pointcloud = enable_pointcloud

        self.left = left
        self.right = right

        self.left_rectify_maps: RectifyMaps | None = None
        self.right_rectify_maps: RectifyMaps | None = None

        self.has_imu = False
        self._imu_stopped = threading.Event()
        """Set once the camera starts closing, so IMU readings that still arrive are dropped instead of handed on."""

        self.pipeline, self.device = LuxonisCameraAdapter.create_pipeline(left.camera_device)
        self.camera = self.pipeline
        try:
            self._build_and_start(on_imu)
        except Exception:
            # The device is booted and claimed by now. Left open, it stays unavailable until this process exits.
            self.stop()
            raise

    def _build_and_start(self, on_imu: Callable[[ImuSample], None] | None):
        left, right = self.left, self.right
        self.left_camera_node, node_left, node_left_compressed = LuxonisCameraAdapter.create_camera_node(pipeline=self.pipeline, camera_config=left)
        self.right_camera_node, node_right, node_right_compressed = LuxonisCameraAdapter.create_camera_node(pipeline=self.pipeline, camera_config=right)

        stereo = self.pipeline.create(dai.node.StereoDepth)
        # stereo.setRectifyEdgeFillColor(0)
        # stereo.enableDistortionCorrection(True)
        # https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/stereo_depth
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.ROBOTICS)
        stereo.setDepthAlign(LuxonisCameraAdapter.get_depthai_camera_socket(self.right.camera_type)) # Align to right camera
        stereo.initialConfig.postProcessing.thresholdFilter.maxRange = int(self.right.stereo_max_range_mm)
        
        node_left.link(stereo.left)
        node_right.link(stereo.right)

        sync = self.pipeline.create(dai.node.Sync)
        sync.setSyncThreshold(datetime.timedelta(milliseconds=int(self.right.sync_threshold_ms)))

        output_node_left = node_left_compressed if node_left_compressed is not None else node_left
        output_node_right = node_right_compressed if node_right_compressed is not None else node_right

        sync.inputs["left"].setMaxSize(self.left.buffer_size)
        sync.inputs["left"].setBlocking(False)
        output_node_left.link(sync.inputs["left"])

        sync.inputs["right"].setMaxSize(self.right.buffer_size)
        sync.inputs["right"].setBlocking(False)
        output_node_right.link(sync.inputs["right"])

        sync.inputs["depth"].setMaxSize(self.right.buffer_size)
        sync.inputs["depth"].setBlocking(False)
        stereo.depth.link(sync.inputs["depth"])

        if self.enable_pointcloud:
            rgbd = self.pipeline.create(dai.node.RGBD)
            rgbd.setDepthUnits(dai.StereoDepthConfig.AlgorithmControl.DepthUnit.METER)

            manip = self.pipeline.create(dai.node.ImageManip)
            manip.initialConfig.setFrameType(dai.ImgFrame.Type.RGB888p)
            manip.setMaxOutputFrameSize(self.right.image_size[0] * self.right.image_size[1] * 3)
            manip.inputImage.setBlocking(False)
            manip.inputImage.setMaxSize(self.right.buffer_size)
            node_right.link(manip.inputImage)

            rgbd.inColor.setBlocking(False)
            rgbd.inColor.setMaxSize(self.right.buffer_size)
            manip.out.link(rgbd.inColor)

            rgbd.inDepth.setBlocking(False)
            rgbd.inDepth.setMaxSize(self.right.buffer_size)
            stereo.depth.link(rgbd.inDepth)
            self.q_pointcloud = rgbd.pcl.createOutputQueue(maxSize=self.right.buffer_size, blocking=False)

        self.q_sync = sync.out.createOutputQueue(maxSize=self.right.buffer_size, blocking=False)

        self.has_imu = self.device.getConnectedIMU().startswith(FUSING_IMU)
        if on_imu is not None:
            if self.has_imu:
                self._create_imu_node(on_imu)
            else:
                logger.warning(f"The gripper camera has no {FUSING_IMU} IMU (found {self.device.getConnectedIMU()!r}), so it cannot be read.")

        self.left_input_queue = self.left_camera_node.inputControl.createInputQueue()
        self.right_input_queue = self.right_camera_node.inputControl.createInputQueue()

        try:
            self.pipeline.start()
        except Exception:
            clear_device_cache()
            raise

    def _create_imu_node(self, on_imu: Callable[[ImuSample], None]):
        imu = self.pipeline.create(dai.node.IMU)
        imu.enableIMUSensor([
            dai.IMUSensor.LINEAR_ACCELERATION,
            dai.IMUSensor.GYROSCOPE_CALIBRATED,
            dai.IMUSensor.GAME_ROTATION_VECTOR,
        ], IMU_RATE_HZ)
        # Send every reading right away rather than in batches.
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(1)

        def handle(message: dai.IMUData):
            if self._imu_stopped.is_set():
                return
            for packet in message.packets:
                acceleration, gyroscope, rotation = packet.acceleroMeter, packet.gyroscope, packet.rotationVector
                on_imu(ImuSample(
                    timestamp=gyroscope.getTimestamp().total_seconds(),
                    linear_acceleration=np.array([acceleration.x, acceleration.y, acceleration.z]),
                    angular_velocity=np.array([gyroscope.x, gyroscope.y, gyroscope.z]),
                    orientation=np.array([rotation.i, rotation.j, rotation.k, rotation.real]),
                ))

        # Only the callback is used. The queue itself just keeps the last message.
        self.q_imu = imu.out.createOutputQueue(maxSize=1, blocking=False)
        self.q_imu.addCallback(handle)

    def get_gripper_intrinsics(self, camera_type: RGBCameras):
        """Returns M and D from the hardware factory calibration if available."""
        try:
            calib = self.device.readCalibration()
            M = np.array(calib.getCameraIntrinsics(LuxonisCameraAdapter.get_depthai_camera_socket(camera_type), camera_type.config.image_size[1], camera_type.config.image_size[0]), dtype=np.float64)
            D = np.array(calib.getDistortionCoefficients(LuxonisCameraAdapter.get_depthai_camera_socket(camera_type)), dtype=np.float64)
            return M, D
        except Exception as e:
            logger.warning(f"could not read calibration from OAK-D: {e}")
        return None, None
        
    def is_open(self):
        return self.pipeline is not None and self.device is not None and self.pipeline.isRunning() and not self.device.isClosed()

    def get_frames(self):
        if not self.is_open():
            raise RuntimeError("Camera is not running.")

        empty_left_or_right_frame = ImageFrame(image=np.zeros((self.left.image_size[1], self.left.image_size[0], 3), dtype=np.uint8), timestamp=0, frame_number=0)
            
        while True:
            msgGroup = self.q_sync.get()
            if msgGroup is not None:
                msgNames = msgGroup.getMessageNames()
                frame_left_msg = msgGroup["left"] if "left" in msgNames else None
                frame_right_msg = msgGroup["right"] if "right" in msgNames else None
                frame_depth_msg = msgGroup["depth"] if "depth" in msgNames else None

                pointcloud = None
                pointcloud_color = None
                if self.enable_pointcloud:
                    frame_pointcloud_msg = None
                    while self.q_pointcloud.has():
                        frame_pointcloud_msg = self.q_pointcloud.tryGet()
                    if frame_pointcloud_msg is None:
                        frame_pointcloud_msg = self.q_pointcloud.get()
                    if frame_pointcloud_msg is not None:
                        pointcloud, pointcloud_color = frame_pointcloud_msg.getPointsRGB()
                
                if frame_depth_msg:
                    timestamp = frame_depth_msg.getTimestamp().total_seconds()
                    sequence_num = frame_depth_msg.getSequenceNum()
                    if frame_left_msg:
                        left_frame = LuxonisCameraAdapter.dai_message_to_image_frame(frame_left_msg)
                    else:
                        left_frame = empty_left_or_right_frame
                    if frame_right_msg:
                        right_frame = LuxonisCameraAdapter.dai_message_to_image_frame(frame_right_msg)
                    else:
                        right_frame = empty_left_or_right_frame
                    
                    depth_frame = frame_depth_msg.getFrame()
                    
                    synced_image = SyncedImageFrame(
                        timestamp=timestamp,
                        left=left_frame,
                        right=right_frame,
                        center=None,
                        depth=depth_frame,
                        pointcloud=pointcloud,
                        pointcloud_color=pointcloud_color
                    )
                    yield synced_image
                else:
                    logger.warning("No depth frame received.")

    def stop(self):
        """Closes the device, even if stopping the pipeline fails. Safe to call more than once, and after
        `__init__()` failed part way."""
        # The IMU callback is not removed with removeCallback(), which could deadlock against a reading
        # that is waiting for the GIL. It just stops handing readings on.
        self._imu_stopped.set()
        try:
            self.pipeline.stop()
        except Exception as error:
            logger.warning(f"Could not stop the gripper camera pipeline cleanly: {error}")
        finally:
            try:
                self.device.close()
            except Exception as error:
                logger.warning(f"Could not close the gripper camera device cleanly: {error}")


    def focus_roi(self, roi: list[int], camera_type: RGBCameras | None = None):
        ctrl = dai.CameraControl()
        ctrl.setAutoExposureRegion(*roi)
        ctrl.setAutoFocusRegion(*roi)

        if camera_type == self.left.camera_type and hasattr(self, 'left_input_queue'):
            self.left_input_queue.send(ctrl)
        elif camera_type == self.right.camera_type and hasattr(self, 'right_input_queue'):
            self.right_input_queue.send(ctrl)

    def set_manual_exposure(self, exposure_time: int, iso: int, camera_type: RGBCameras | None = None):
        ctrl = dai.CameraControl()
        ctrl.setManualExposure(exposure_time, iso)
        logging.info(f"Setting runtime manual exposure for {camera_type.name if camera_type else 'all'} to {exposure_time=} and {iso=}")

        if camera_type == self.left.camera_type and hasattr(self, 'left_input_queue'):
            self.left_input_queue.send(ctrl)
        elif camera_type == self.right.camera_type and hasattr(self, 'right_input_queue'):
            self.right_input_queue.send(ctrl)

    def set_auto_exposure(self, limit_max: int | None = None, camera_type: RGBCameras | None = None):
        ctrl = dai.CameraControl()
        ctrl.setAutoExposureEnable()
        if limit_max is not None:
            ctrl.setAutoExposureLimit(limit_max)
        logging.info(f"Setting runtime auto exposure for {camera_type.name if camera_type else 'all'} with {limit_max=}")

        if camera_type == self.left.camera_type and hasattr(self, 'left_input_queue'):
            self.left_input_queue.send(ctrl)
        elif camera_type == self.right.camera_type and hasattr(self, 'right_input_queue'):
            self.right_input_queue.send(ctrl)

    def set_manual_white_balance(self, color_temperature: int, camera_type: RGBCameras | None = None):
        """
        Set manual white balance.
        
        Args:
            color_temperature: Value between 1000 and 12000.
            camera_type: The camera to apply this to.
        """
        ctrl = dai.CameraControl()
        ctrl.setManualWhiteBalance(color_temperature)
        logging.info(f"Setting runtime manual white balance for {camera_type.name if camera_type else 'all'} to {color_temperature=}K")

        if camera_type == self.left.camera_type and hasattr(self, 'left_input_queue'):
            self.left_input_queue.send(ctrl)
        elif camera_type == self.right.camera_type and hasattr(self, 'right_input_queue'):
            self.right_input_queue.send(ctrl)

    def set_auto_white_balance(self, camera_type: RGBCameras | None = None):
        ctrl = dai.CameraControl()
        ctrl.setAutoWhiteBalanceMode(dai.CameraControl.AutoWhiteBalanceMode.AUTO)
        logging.info(f"Setting runtime auto white balance for {camera_type.name if camera_type else 'all'}")

        if camera_type == self.left.camera_type and hasattr(self, 'left_input_queue'):
            self.left_input_queue.send(ctrl)
        elif camera_type == self.right.camera_type and hasattr(self, 'right_input_queue'):
            self.right_input_queue.send(ctrl)
