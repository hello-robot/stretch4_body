"""
Adapter for connecting and controlling a single Luxonis camera.
"""
import time
import threading
from collections import deque

import numpy as np
import depthai as dai
import logging
import psutil

logger = logging.getLogger(__name__)

from stretch4_body.subsystem.cameras.enums.rgb_camera import RGBCameras
from stretch4_body.subsystem.cameras.models.rgb_camera_config import RGBCameraConfig
from stretch4_body.subsystem.cameras.adapters.camera_adapter import CameraAdapter
from stretch4_body.subsystem.cameras.models.image_frame import ImageFrame

import contextlib
import tempfile
import json
import os
import glob

from stretch4_body.utils import file_access_utils

CACHE_FILE_PATH = os.path.join(tempfile.gettempdir(), f"luxonis_device_cache_{os.getuid()}.json")
CACHE_EXPIRY_SECONDS = 24 * 60 * 60  # Invalidate after 24 hours
CAMERA_HEALTH_DIR = "/tmp/stretch_zmq/health"

# Shared by every user, since the USB devices are: a probe by one user's process can collide with
# another user's process booting the same device.
DEVICE_LOCK_PATH = os.path.join(tempfile.gettempdir(), "luxonis_device_open.lock")


@contextlib.contextmanager
def luxonis_device_lock():
    """Holds an exclusive, cross-process lock while finding and booting a Luxonis device.

    Finding a device can mean opening every uncached device to read its product name, and opening
    one boots it, which takes it off the list of available devices until it is closed again. Two
    processes doing this at once (e.g. the head and gripper camera nodes from one launch file) can
    try to open the same device at the same moment, or find their own device missing because the
    other process is probing it, and fail to connect. The lock is a flock, so the kernel releases it
    if its holder dies.
    """
    if not file_access_utils.acquire_lock(DEVICE_LOCK_PATH, blocking=False):
        logger.info("Waiting for another process to finish opening its Luxonis device...")
        file_access_utils.acquire_lock(DEVICE_LOCK_PATH, blocking=True)
    try:
        yield
    finally:
        file_access_utils.release_lock(DEVICE_LOCK_PATH)


def _load_cache():
    try:
        if os.path.exists(CACHE_FILE_PATH):
            with open(CACHE_FILE_PATH, 'r') as f:
                return json.load(f)
    except Exception as e:
        logger.warning(f"Failed to load device cache: {e}")
    return {}

def _save_cache(cache_data):
    # Written to a temporary file and renamed over the cache, so that a reader never sees a
    # half-written file.
    tmp_path = f"{CACHE_FILE_PATH}.{os.getpid()}.tmp"
    try:
        with open(tmp_path, 'w') as f:
            json.dump(cache_data, f)
        os.replace(tmp_path, CACHE_FILE_PATH)
    except Exception as e:
        logger.warning(f"Failed to save device cache: {e}")
        with contextlib.suppress(OSError):
            os.remove(tmp_path)

def clear_device_cache():
    try:
        if os.path.exists(CACHE_FILE_PATH):
            os.remove(CACHE_FILE_PATH)
            logger.info(f"Cleared cache at {CACHE_FILE_PATH}")
    except Exception as e:
        logger.warning(f"Failed to clear device cache: {e}")

def get_device_port_by_product_name(product_name:str):
    """When multiple Luxonis cameras are connected, we should query their serial number to use them."""
    devices = dai.Device.getAllAvailableDevices()


    cache_data = _load_cache()
    current_time = time.time()

    # Check cache first
    for info in devices:
        cached_device = cache_data.get(info.deviceId)
        if cached_device:
            # Check expiry
            if current_time - cached_device.get("timestamp", 0) <= CACHE_EXPIRY_SECONDS:
                if cached_device.get("product_name") == product_name:
                    logger.info(f"Found cached device for {product_name=}")
                    return info.name

    # If not found in cache, fallback and update cache
    for info in devices:
        # Skip if we already have valid cache for this specific device
        cached_device = cache_data.get(info.deviceId)
        if cached_device and current_time - cached_device.get("timestamp", 0) <= CACHE_EXPIRY_SECONDS:
            continue

        with dai.Device(maxUsbSpeed=dai.UsbSpeed.SUPER_PLUS, nameOrDeviceId=info.deviceId) as device:
            actual_product_name = device.getProductName()
            logger.info(f"Found device {actual_product_name}. Looking for {product_name=}")
            
            cache_data[info.deviceId] = {
                "product_name": actual_product_name,
                "timestamp": current_time,
                "name": info.name
            }
            _save_cache(cache_data)

            if product_name == actual_product_name:
                # return info.deviceId
                device.close()
                time.sleep(1) # Sleep is needed so that device goes back to ready state, it's quite slow. TODO: cache this value.
                return info.name
            
    raise RuntimeError(_get_luxonis_diagnostics_message(product_name))


class LuxonisCameraAdapter(CameraAdapter):
    """This adapter has the logic to interface with the Luxonis DepthAI api to build and open camera streams."""


    @staticmethod
    def get_depthai_camera_socket(camera_type: RGBCameras):
        # A compressed variant is the same physical sensor on the same socket.
        camera_type = camera_type.base
        if camera_type == RGBCameras.head_left:
            return dai.CameraBoardSocket.CAM_C
        if camera_type == RGBCameras.head_right:
            return dai.CameraBoardSocket.CAM_B
        if camera_type == RGBCameras.head_center:
            return dai.CameraBoardSocket.CAM_A
        
        if camera_type == RGBCameras.gripper_left:
            return dai.CameraBoardSocket.CAM_B
        if camera_type == RGBCameras.gripper_right:
            return dai.CameraBoardSocket.CAM_C

        raise Exception(f"{camera_type} is not supported as a Luxonis device.")

    @staticmethod
    def create_camera_node(pipeline: dai.Pipeline, camera_config: RGBCameraConfig) -> tuple[dai.node.Camera, dai.Node.Output, dai.Node.Output|None]:
        """
        Takes a dai.Pipeline reference and adds a camera node to it.
        """
        board_socket = LuxonisCameraAdapter.get_depthai_camera_socket(
            camera_type=camera_config.camera_type
        )

        buffer_size = camera_config.buffer_size
        fps = camera_config.fps
        node = pipeline.create(dai.node.Camera)
        # node.setNumFramesPools(isp=buffer_size, raw=buffer_size, imgmanip=buffer_size)
        node.setSensorType(dai.CameraSensorType.COLOR)
        node.build(boardSocket=board_socket, sensorFps=fps)

        if camera_config.use_auto_exposure:
            node.initialControl.setAutoExposureEnable()
            if camera_config.limit_max is not None:
                node.initialControl.setAutoExposureLimit(camera_config.limit_max)
            logging.info(f"Setting auto exposure for {camera_config.camera_type} with {camera_config.limit_max=}")
        else:
            if camera_config.exposure_time is None or camera_config.iso is None:
                raise ValueError("exposure_time and iso must be set when use_auto_exposure is False")
            logging.info(f"Setting manual exposure for {camera_config.camera_type} to {camera_config.exposure_time=} and {camera_config.iso=}")
            node.initialControl.setManualExposure(camera_config.exposure_time, camera_config.iso)
            

        camera_output = node.requestOutput(
            size=camera_config.image_size[::-1],
            fps=fps,
            type=dai.ImgFrame.Type.NV12,
            resizeMode=dai.ImgResizeMode.CROP,
            enableUndistortion=False,
        )

        logger.info(f"camera_config: {camera_config}")
        camera_output_compressed = None
        if camera_config.is_compressed:
            videoEncoder = pipeline.create(dai.node.VideoEncoder)
            # videoEncoder.setNumFramesPool(buffer_size)
            videoEncoder.build(
                camera_output, 
                frameRate=fps, 
                profile=dai.VideoEncoderProperties.Profile.MJPEG, 
                lossless=camera_config.is_lossless, 
                quality=camera_config.jpeg_quality
            )
            camera_output_compressed = videoEncoder.bitstream

        return node, camera_output, camera_output_compressed

    @staticmethod
    def create_pipeline(luxonis_device_product_name:str) -> tuple[dai.Pipeline, dai.Device]:
        # Held until our device is booted and claimed, so the next process to look for its device
        # sees ours as taken rather than mid-boot.
        with luxonis_device_lock():
            device_port = get_device_port_by_product_name(luxonis_device_product_name)
            device = dai.Device(maxUsbSpeed=dai.UsbSpeed.SUPER_PLUS, nameOrDeviceId=device_port)
        pipeline = dai.Pipeline(defaultDevice=device)

        logger.info(f"DeviceID: {device.getDeviceInfo().getDeviceId()}")
        logger.info(f"USB Port: {device_port}")
        logger.info(f"USB speed: {device.getUsbSpeed()}")
        logger.info(f"Connected cameras: {device.getConnectedCameras()}")

        pipeline.setXLinkChunkSize(0)

        return pipeline, device

    def is_open(self):
        return self.pipeline is not None and self.device is not None and self.pipeline.isRunning() and not self.device.isClosed()

    def open(self):
        self._camera_health = {}
        self.pipeline, self.device = LuxonisCameraAdapter.create_pipeline(self.camera_config.camera_device)
        self.camera = self.pipeline

        self.camera_node, node_output, node_output_compressed = LuxonisCameraAdapter.create_camera_node(
            pipeline=self.pipeline, camera_config=self.camera_config
        )

        output_node = node_output_compressed if node_output_compressed is not None else node_output

        self.output_queue = output_node.createOutputQueue(maxSize=1, blocking=False)
        self.input_queue = self.camera_node.inputControl.createInputQueue()

        try:
            self.pipeline.start()
        except Exception:
            clear_device_cache()
            raise

    def stop(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass
        if self.device is not None:
            try:
                self.device.close()
            except Exception:
                pass


    @staticmethod
    def dai_message_to_image_frame(
        message: dai.ImgFrame,
    ):
        # https://docs.luxonis.com/hardware/platform/deploy/frame-sync/
        timestamp = message.getTimestamp().total_seconds() # Timestamp synced with the host computer clock
        sequence_number = message.getSequenceNum()
        
        if message.getType() == dai.ImgFrame.Type.BITSTREAM:
            """If the luxonis pipeline returns a compressed image, it will not be compressed here, just passed as is."""
            return ImageFrame(image = message.getData(), timestamp=timestamp, frame_number=sequence_number, compression_format="jpeg")
        else:
            color_image = message.getCvFrame()
            return ImageFrame( image=color_image, timestamp=timestamp, frame_number=sequence_number)

    @staticmethod
    def get_frame_from_output_queue(
        output_queue: dai.MessageQueue,
        stop_event: threading.Event|None = None
    ):
        while True:
            if stop_event is not None and stop_event.is_set():
                raise RuntimeError("Stop requested while waiting for Luxonis camera frame")
            try:
                message: dai.ImgFrame = output_queue.get(timeout=0.1)
                if message is None:
                    continue
                yield LuxonisCameraAdapter.dai_message_to_image_frame(message)
            except Exception as e:
                logging.error(f"Error getting frame from output queue: {e}")

    @staticmethod
    def get_frame_from_output_queue_no_block(
        output_queue: dai.MessageQueue
    ):
        while True:
            message: dai.ImgFrame | None = output_queue.tryGet()
            if message is not None:
                yield LuxonisCameraAdapter.dai_message_to_image_frame(message)
            else:
                yield None


    def get_frames(self):
        if not self.is_open():
            raise RuntimeError("Camera is not running.")
            
        for frame in LuxonisCameraAdapter.get_frame_from_output_queue(
            self.output_queue,
            stop_event=self.stop_event
        ):
            self.record_health(frame, self.camera_config)
            yield frame

    def record_health(self, frame: ImageFrame, camera_config: RGBCameraConfig):
        now = time.monotonic()
        if not self._camera_health:
            process = psutil.Process()
            self.camera_health = {
                'role': camera_config.camera_type.base.name.split('_')[0],
                'process_name': process.name(),
                'process_start_time': process.create_time(),
                'streams': {},
            }
            self._health_last_publish = now
            self._health_last_device_read = now - 10.0

        name = camera_config.camera_type.base.name
        if name not in self._camera_health:
            self._camera_health[name] = {
                'sequence': frame.frame_number - 1,
                'arrival': now,
                'arrivals': deque(),
            }
            self.camera_health['streams'][name] = {
                'frames': 0, 'dropped_frames': 0, 'late_frames': 0,
                'max_gap_s': 0.0, 'fps': 0.0,
                'configured_fps': camera_config.fps,
                'resolution': camera_config.image_size[::-1],
            }
        state = self._camera_health[name]
        health = self.camera_health['streams'][name]
        gap = now - state['arrival']
        health['frames'] += 1
        health['dropped_frames'] += max(0, frame.frame_number - state['sequence'] - 1)
        health['late_frames'] += gap > 1.5 / camera_config.fps
        health['max_gap_s'] = max(health['max_gap_s'], gap)
        state['sequence'] = frame.frame_number
        state['arrival'] = now
        state['arrivals'].append(now)

        if now - self._health_last_publish < 1.0:
            return
        self._health_last_publish = now
        for name, state in self._camera_health.items():
            while state['arrivals'] and state['arrivals'][0] <= now - 1.0:
                state['arrivals'].popleft()
            self.camera_health['streams'][name]['fps'] = len(state['arrivals'])

        if now - self._health_last_device_read >= 10.0:
            self._health_last_device_read = now
            for key, method in (
                ('chip_temperature_c', 'getChipTemperature'),
                ('leon_css_cpu_usage', 'getLeonCssCpuUsage'),
                ('leon_mss_cpu_usage', 'getLeonMssCpuUsage'),
            ):
                try:
                    read = getattr(self.device, method, None)
                    if read is not None:
                        self.camera_health[key] = read().average
                except Exception:
                    self.camera_health.pop(key, None)

        path = os.path.join(CAMERA_HEALTH_DIR, f"camera_{self.camera_health['role']}.json")
        tmp_path = f"{path}.{os.getpid()}.tmp"
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(tmp_path, 'w') as f:
                json.dump(self.camera_health, f, allow_nan=False)
            os.replace(tmp_path, path)
        except (OSError, ValueError):
            with contextlib.suppress(OSError):
                os.remove(tmp_path)
    
    def get_next(self):
        return next(self.get_frames())

    def focus_roi(self, roi: list[int], camera_type: RGBCameras | None = None):
        if not hasattr(self, 'input_queue'):
            return
        logger.info(f"Setting roi {roi} for {camera_type.name}")
        ctrl = dai.CameraControl()
        ctrl.setAutoExposureRegion(*roi)
        ctrl.setAutoFocusRegion(*roi)
        self.input_queue.send(ctrl)

    def set_manual_exposure(self, exposure_time: int, iso: int, camera_type: RGBCameras | None = None):
        """
        exposure_time: Exposure time
        iso: Sensitivity as ISO value, usual range 100..1600
        """
        if not hasattr(self, 'input_queue'):
            return
        if iso < 100 or iso > 1600:
            raise ValueError("iso value has to be between 100 and 1600")
        logging.info(f"Setting runtime manual exposure for {self.camera_config.camera_type} to {exposure_time=} and {iso=}")
        ctrl = dai.CameraControl()
        ctrl.setManualExposure(exposure_time, iso)
        self.input_queue.send(ctrl)

    def set_auto_exposure(self, limit_max: int | None = None, camera_type: RGBCameras | None = None):
        if not hasattr(self, 'input_queue'):
            return
        logging.info(f"Setting runtime auto exposure for {self.camera_config.camera_type} with {limit_max=}")
        ctrl = dai.CameraControl()
        ctrl.setAutoExposureEnable()
        if limit_max is not None:
            ctrl.setAutoExposureLimit(limit_max)
        self.input_queue.send(ctrl)

    def set_manual_white_balance(self, color_temperature: int, camera_type: RGBCameras | None = None):
        """
        Set manual white balance.
        
        Args:
            color_temperature: Light source color temperature in kelvins, between 1000 and 12000.
            camera_type: The camera to apply this to.
        """
        if not hasattr(self, 'input_queue'):
            return
        if color_temperature < 1000 or color_temperature > 12000:
            raise ValueError("color_temperature value has to be between 1000 and 12000")
        logging.info(f"Setting runtime manual white balance for {self.camera_config.camera_type} to {color_temperature=}K")
        ctrl = dai.CameraControl()
        ctrl.setManualWhiteBalance(color_temperature)
        self.input_queue.send(ctrl)

    def set_auto_white_balance(self, camera_type: RGBCameras | None = None):
        if not hasattr(self, 'input_queue'):
            return
        logging.info(f"Setting runtime auto white balance for {self.camera_config.camera_type}")
        ctrl = dai.CameraControl()
        ctrl.setAutoWhiteBalanceMode(dai.CameraControl.AutoWhiteBalanceMode.AUTO)
        self.input_queue.send(ctrl)

    def set_brightness(self, value: int, camera_type: RGBCameras | None = None):
        """
        Set image brightness.
        
        Args:
            value: Brightness, range -10..10, default 0
            camera_type: The camera to apply this to.
        """
        if not hasattr(self, 'input_queue'):
            return
        if value < -10 or value > 10:
            raise ValueError("brightness value has to be between -10 and 10")
        logging.info(f"Setting runtime brightness for {self.camera_config.camera_type} to {value}")
        ctrl = dai.CameraControl()
        ctrl.setBrightness(value)
        self.input_queue.send(ctrl)

    def set_contrast(self, value: int, camera_type: RGBCameras | None = None):
        """
        Set image contrast.
        
        Args:
            value: Contrast, range -10..10, default 0
            camera_type: The camera to apply this to.
        """
        if not hasattr(self, 'input_queue'):
            return
        if value < -10 or value > 10:
            raise ValueError("contrast value has to be between -10 and 10")
        logging.info(f"Setting runtime contrast for {self.camera_config.camera_type} to {value}")
        ctrl = dai.CameraControl()
        ctrl.setContrast(value)
        self.input_queue.send(ctrl)

    def set_saturation(self, value: int, camera_type: RGBCameras | None = None):
        """
        Set image saturation.
        
        Args:
            value: Saturation, range -10..10, default 0
            camera_type: The camera to apply this to.
        """
        if not hasattr(self, 'input_queue'):
            return
        if value < -10 or value > 10:
            raise ValueError("saturation value has to be between -10 and 10")
        logging.info(f"Setting runtime saturation for {self.camera_config.camera_type} to {value}")
        ctrl = dai.CameraControl()
        ctrl.setSaturation(value)
        self.input_queue.send(ctrl)

    def set_sharpness(self, value: int, camera_type: RGBCameras | None = None):
        """
        Set image sharpness.
        
        Args:
            value: Sharpness, range 0..4, default 1
            camera_type: The camera to apply this to.
        """
        if not hasattr(self, 'input_queue'):
            return
        if value < 0 or value > 4:
            raise ValueError("sharpness value has to be between 0 and 4")
        logging.info(f"Setting runtime sharpness for {self.camera_config.camera_type} to {value}")
        ctrl = dai.CameraControl()
        ctrl.setSharpness(value)
        self.input_queue.send(ctrl)


def _get_luxonis_diagnostics_message(product_name: str) -> str:
    luxonis_devices = []
    # Scan all USB devices in sysfs
    for dev_dir in glob.glob("/sys/bus/usb/devices/*"):
        vendor_path = os.path.join(dev_dir, "idVendor")
        product_path = os.path.join(dev_dir, "idProduct")
        if os.path.exists(vendor_path) and os.path.exists(product_path):
            try:
                with open(vendor_path, 'r') as f:
                    vendor_id = f.read().strip()
                with open(product_path, 'r') as f:
                    product_id = f.read().strip()
                
                # Luxonis Vendor ID is 03e7
                if vendor_id == "03e7":
                    busnum_path = os.path.join(dev_dir, "busnum")
                    devnum_path = os.path.join(dev_dir, "devnum")
                    with open(busnum_path, 'r') as f:
                        bus = int(f.read().strip())
                    with open(devnum_path, 'r') as f:
                        dev = int(f.read().strip())
                    
                    usb_product_name = ""
                    product_name_path = os.path.join(dev_dir, "product")
                    if os.path.exists(product_name_path):
                        with open(product_name_path, 'r') as f:
                            usb_product_name = f.read().strip()
                            
                    dev_path = f"/dev/bus/usb/{bus:03d}/{dev:03d}"
                    luxonis_devices.append({
                        "vendor_id": vendor_id,
                        "product_id": product_id,
                        "bus": bus,
                        "dev": dev,
                        "dev_path": dev_path,
                        "product_name": usb_product_name
                    })
            except Exception:
                pass

    if not luxonis_devices:
        return f"Could not find the {product_name} device. Is it connected?"

    # Find processes using those device paths
    dev_paths = [d["dev_path"] for d in luxonis_devices]
    pid_to_paths = {}
    for pid_dir in glob.glob("/proc/[0-9]*"):
        pid = os.path.basename(pid_dir)
        fd_dir = os.path.join(pid_dir, "fd")
        if not os.path.isdir(fd_dir):
            continue
        try:
            for fd in os.listdir(fd_dir):
                fd_path = os.path.join(fd_dir, fd)
                try:
                    target = os.readlink(fd_path)
                    if target in dev_paths:
                        if pid not in pid_to_paths:
                            pid_to_paths[pid] = []
                        pid_to_paths[pid].append(target)
                except (OSError, ValueError):
                    pass
        except Exception:
            pass

    msg_lines = [f"Could not find the {product_name} device."]
    
    if pid_to_paths:
        msg_lines.append(f"A Luxonis device was found on the USB bus, but it is currently in use by the following process(es):")
        for pid, paths in pid_to_paths.items():
            cmdline_path = f"/proc/{pid}/cmdline"
            cmd = "unknown"
            if os.path.exists(cmdline_path):
                try:
                    with open(cmdline_path, 'r') as f:
                        cmd = f.read().replace('\x00', ' ').strip()
                except Exception:
                    pass
            msg_lines.append(f"  - PID {pid}: {cmd}")
        msg_lines.append("")
        msg_lines.append("To bring it back, please close the script or processes using it.")
        msg_lines.append("Alternatively, you can restart the robot.")
    else:
        msg_lines.append("A Luxonis device was found on the USB bus, but we could not identify the process using it.")
        msg_lines.append("It might be in a locked/inactive state or used by an unreadable system/root process.")
        msg_lines.append("")
        msg_lines.append("To bring it back, please try restarting the robot.")
        
    return "\n".join(msg_lines)

